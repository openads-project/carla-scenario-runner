#!/usr/bin/env python

# Copyright (c) 2018-2020 Intel Corporation
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.

"""
Welcome to CARLA scenario_runner

This is the main script to be executed when running a scenario.
It loads the scenario configuration, loads the scenario and manager,
and finally triggers the scenario execution.
"""

import traceback
import argparse
from argparse import RawTextHelpFormatter
from datetime import datetime
try:
    from packaging.version import Version
except ImportError:
    from distutils.version import LooseVersion as Version  # Python 2 fallback
import importlib
import os
import signal
import sys
import time
import json

try:
    # requires Python 3.8+
    from importlib.metadata import metadata

    def get_carla_version():
        return Version(metadata("carla")["Version"])
except ModuleNotFoundError:
    # backport checking for older Python versions; module is deprecated
    import pkg_resources

    def get_carla_version():
        return Version(pkg_resources.get_distribution("carla").version)

import carla

from srunner.scenarioconfigs.openscenario_configuration import OpenScenarioConfiguration
from srunner.scenariomanager.scenario_manager import ScenarioManager
from srunner.scenarios.open_scenario import OpenScenario
from srunner.scenarios.route_scenario import RouteScenario
from srunner.tools.scenario_parser import ScenarioConfigurationParser
from srunner.tools.route_parser import RouteParser
from srunner.tools.scenario_class_loader import ScenarioClassLoader
from srunner.scenariomanager.simulation_data import SimulationData
from srunner.scenariomanager.scenario_state import ScenarioState
from srunner.tools.actor_factory import request_new_actor
from srunner.tools.map_utils import resolve_map_name
from srunner.tools.actor_state import destroy_actors
from srunner.tools.osc_globals import clear_osc_global_params
# OpenSCENARIO 2.0 support requires antlr4-python3-runtime (the parser is
# generated with ANTLR 4.9.3, the version that packages like omegaconf accept).
# Import lazily so every other mode works without it; --openscenario2 reports
# the missing dependency.
try:
    from srunner.tools.osc2_helper import OSC2Helper
    from srunner.scenarios.osc2_scenario import OSC2Scenario
    from srunner.scenarioconfigs.osc2_scenario_configuration import OSC2ScenarioConfiguration
    OSC2_SUPPORT = True
except Exception:  # antlr missing or incompatible
    OSC2_SUPPORT = False

# Minimum version of CARLA that is required
MIN_CARLA_VERSION = '1.0'


class ScenarioRunner(object):

    """
    This is the core scenario runner module. It is responsible for
    running (and repeating) a single scenario or a list of scenarios.

    Usage:
    scenario_runner = ScenarioRunner(args)
    scenario_runner.run()
    del scenario_runner
    """

    ego_vehicles = []

    # Tunable parameters
    client_timeout = 120.0  # in seconds
    wait_for_world = 60.0  # in seconds

    # CARLA world and scenario handlers
    world = None
    manager = None

    finished = False

    # OpenADS: sensors of other clients, None without a snapshot
    preexisting_sensor_ids = None

    additional_scenario_module = None

    agent_instance = None
    module_agent = None

    def __init__(self, args):
        """
        Setup CARLA client and world
        Setup ScenarioManager
        """
        self._args = args

        # --passive: another client is the tick master. Set before any world is prepared,
        # also by the scenario configurations that load a map.
        SimulationData.set_passive(self._args.passive)

        # Registered once, so --scenario and --route resolve the same classes.
        ScenarioClassLoader.set_additional_paths(args.additionalScenario)

        if args.timeout:
            self.client_timeout = float(args.timeout)

        # First of all, we need to create the client that will send the requests
        # to the simulator. Here we'll assume the simulator is accepting
        # requests in the localhost at port 2000.
        self.client = carla.Client(args.host, int(args.port))
        self.client.set_timeout(self.client_timeout)
        carla_version = get_carla_version()
        if carla_version < Version(MIN_CARLA_VERSION):
            raise ImportError(
                "CARLA version {} or newer required. CARLA version found: {}".format(
                    MIN_CARLA_VERSION, carla_version
                )
            )

        # Load agent if requested via command line args
        # If something goes wrong an exception will be thrown by importlib (ok here)
        if self._args.agent is not None:
            module_name = os.path.basename(args.agent).split('.')[0]
            sys.path.insert(0, os.path.dirname(args.agent))
            self.module_agent = importlib.import_module(module_name)

        # Create the ScenarioManager
        self.manager = ScenarioManager(self._args.debug, self._args.sync, self._args.timeout, self._args.rtFactor)

        # Create signal handler for SIGINT
        self._shutdown_requested = False
        if sys.platform != 'win32':
            signal.signal(signal.SIGHUP, self._signal_handler)
        signal.signal(signal.SIGINT, self._signal_handler)
        signal.signal(signal.SIGTERM, self._signal_handler)

        self._start_wall_time = datetime.now()

    def destroy(self):
        """
        Cleanup and delete actors, ScenarioManager and CARLA world
        """

        self._cleanup()
        if self.manager is not None:
            del self.manager
        if self.world is not None:
            del self.world
        if self.client is not None:
            del self.client

    def _signal_handler(self, signum, frame):
        """
        Terminate scenario ticking when receiving a signal interrupt
        """
        self._shutdown_requested = True
        if self.manager:
            self.manager.stop_scenario()
            self._cleanup()
            if not self.manager.get_running_status():
                raise RuntimeError("Timeout occurred during scenario execution")

    def _get_scenario_class_or_fail(self, scenario):
        """
        Get scenario class by scenario name
        If scenario is not supported or not found, exit script
        """
        scenario_class = ScenarioClassLoader.get_scenario_class(scenario, self._args.debug)
        if scenario_class is None:
            print("Scenario '{}' not supported ... Exiting".format(scenario))
            sys.exit(-1)
        return scenario_class

    def _cleanup(self):
        """
        Remove and destroy all actors
        """
        if self.finished:
            return

        self.finished = True

        # Simulation still running and in synchronous mode?
        if self.world is not None and self._args.sync:
            try:
                # Reset to asynchronous mode
                settings = self.world.get_settings()
                settings.synchronous_mode = False
                settings.fixed_delta_seconds = None
                self.world.apply_settings(settings)
                self.client.get_trafficmanager(int(self._args.trafficManagerPort)).set_synchronous_mode(False)
            except RuntimeError:
                sys.exit(-1)

        if self.agent_instance:
            self.agent_instance.destroy()
            self.agent_instance = None

        # Make sure no sensors are left streaming. Actors are destroyed by whoever
        # created them, but a leaked sensor would keep feeding an agent that is gone.
        # Before the egos go, or their sensors are already gone with them and this fails.
        # OpenADS: only sensors of this scenario, so that the sensors of an ego vehicle spawned by
        # another client (waitForEgo) and of background traffic survive for the next scenario.
        # No snapshot, nothing to clean up: _cleanup runs several times per run.
        if self.world is not None and self.preexisting_sensor_ids is not None:
            try:
                own_actor_ids = set()
                # The ego's client may attach sensors after the snapshot; ours go in manager.cleanup().
                if not self._args.waitForEgo:
                    own_actor_ids |= {actor.id for actor in self.ego_vehicles if actor is not None}
                if self.manager and self.manager.other_actors:
                    own_actor_ids |= {actor.id for actor in self.manager.other_actors if actor is not None}
                for sensor in self.world.get_actors().filter('*sensor*'):
                    if sensor.id in self.preexisting_sensor_ids:
                        continue
                    if sensor.parent is not None and sensor.parent.id not in own_actor_ids:
                        continue
                    sensor.stop()
                    sensor.destroy()
            except RuntimeError:
                pass
        self.preexisting_sensor_ids = None

        if self.manager:
            self.manager.cleanup()
        ScenarioState.cleanup()

        if not self._args.waitForEgo:
            destroy_actors(self.ego_vehicles)
        self.ego_vehicles = []

        SimulationData.cleanup()
        clear_osc_global_params()

    def _prepare_ego_vehicles(self, ego_vehicles):
        """
        Spawn or update the ego vehicles
        """

        if not self._args.waitForEgo:
            for vehicle in ego_vehicles:
                self.ego_vehicles.append(request_new_actor(vehicle.model,
                                                                             vehicle.transform,
                                                                             vehicle.rolename,
                                                                             random_location=vehicle.random_location,
                                                                             color=vehicle.color,
                                                                             actor_category=vehicle.category))
        else:
            ego_vehicle_missing = True
            while ego_vehicle_missing:
                self.ego_vehicles = []
                ego_vehicle_missing = False
                for ego_vehicle in ego_vehicles:
                    ego_vehicle_found = False
                    carla_vehicles = SimulationData.get_world().get_actors().filter('vehicle.*')
                    for carla_vehicle in carla_vehicles:
                        if carla_vehicle.attributes['role_name'] == ego_vehicle.rolename:
                            ego_vehicle_found = True
                            self.ego_vehicles.append(carla_vehicle)
                            break
                    if not ego_vehicle_found:
                        ego_vehicle_missing = True
                        break

            for i, _ in enumerate(self.ego_vehicles):
                self.ego_vehicles[i].set_transform(ego_vehicles[i].transform)
                self.ego_vehicles[i].set_target_velocity(carla.Vector3D())
                self.ego_vehicles[i].set_target_angular_velocity(carla.Vector3D())
                self.ego_vehicles[i].apply_control(carla.VehicleControl())

        # set spectator view
        if(len(ego_vehicles) > 0):
            transform_ego = ego_vehicles[0].transform
            transform = carla.Transform(
                carla.Location(transform_ego.location.x, transform_ego.location.y, transform_ego.location.z + 2),
                transform_ego.rotation)

            self.world.get_spectator().set_transform(transform)

        # sync state
        SimulationData.tick_world()

    def _analyze_scenario(self, config):
        """
        Provide feedback about success/failure of a scenario
        """

        # Create the filename
        current_time = str(datetime.now().strftime('%Y-%m-%d-%H-%M-%S'))
        junit_filename = None
        json_filename = None
        config_name = config.name
        if self._args.outputDir != '':
            config_name = os.path.join(self._args.outputDir, config_name)

        if self._args.junit:
            junit_filename = config_name + current_time + ".xml"
        if self._args.json:
            json_filename = config_name + current_time + ".json"
        filename = None
        if self._args.file:
            filename = config_name + current_time + ".txt"

        if not self.manager.analyze_scenario(self._args.output, filename, junit_filename, json_filename):
            print("All scenario tests were passed successfully!")
            return True
        else:
            print("Not all scenario tests were successful")
            if not (self._args.output or filename or junit_filename):
                print("Please run with --output for further information")
            return False

    def _record_criteria(self, criteria, name, success):
        """
        Filter the JSON serializable attributes of the criterias and
        dumps them into a file. This will be used by the metrics manager,
        in case the user wants specific information about the criterias.
        """
        file_name = name[:-4] + ".json"

        # Filter the attributes that aren't JSON serializable
        with open('temp.json', 'w', encoding='utf-8') as fp:

            criteria_dict = {}
            for criterion in criteria:

                criterion_dict = criterion.__dict__
                criteria_dict[criterion.name] = {}

                for key in criterion_dict:
                    if key != "name":
                        try:
                            key_dict = {key: criterion_dict[key]}
                            json.dump(key_dict, fp, sort_keys=False, indent=4)
                            criteria_dict[criterion.name].update(key_dict)
                        except TypeError:
                            pass

        os.remove('temp.json')

        # Save the criteria dictionary into a .json file
        with open(file_name, 'w', encoding='utf-8') as fp:
            json.dump(criteria_dict, fp, sort_keys=False, indent=4)

        # Add final evaluation from scenario to summary 
        if self._args.openscenarios and len(self._args.openscenarios) > 1:
            current_time = str(self._start_wall_time.strftime('%Y-%m-%d-%H-%M-%S')) 
            file_name = name.rsplit("/",1)[0] + "/OpenScenarioSummary_" + current_time + ".json"
            data = {}
            with open(file_name, 'a+', encoding='utf-8') as fp:
                if fp.tell() != 0:
                    fp.seek(0)
                    data = json.loads(fp.read())

            with open(file_name, 'w', encoding='utf-8') as fp:
                data.update({name.rsplit("/",1)[1].split(".")[0]: "SUCCESS" if success else "FAILURE"})
                json.dump(data, fp, sort_keys=False, indent=4)

    def _load_and_wait_for_world(self, town, ego_vehicles=None):
        """
        Load a new CARLA world and hand it to SimulationData
        """

        town = resolve_map_name(self.client, town)

        if self._args.reloadWorld:
            if town.split(".")[-1] == "xodr":
                if os.path.exists(town):
                    with open(town, encoding='utf-8') as xodr_file:
                        try:
                            data = xodr_file.read()
                        except OSError:
                            print('OpenDRIVE file could not be readed.')
                            sys.exit()
                self.world = self.client.generate_opendrive_world(data)
            else:
                self.world = self.client.load_world(town)
        else:
            # if the world should not be reloaded, wait at least until all ego vehicles are ready
            ego_vehicle_found = False
            if self._args.waitForEgo:
                while not ego_vehicle_found and not self._shutdown_requested:
                    vehicles = self.client.get_world().get_actors().filter('vehicle.*')
                    for ego_vehicle in ego_vehicles:
                        ego_vehicle_found = False
                        for vehicle in vehicles:
                            if vehicle.attributes['role_name'] == ego_vehicle.rolename:
                                ego_vehicle_found = True
                                break
                        if not ego_vehicle_found:
                            print("Not all ego vehicles ready. Waiting ... ")
                            time.sleep(1)
                            break

        self.world = self.client.get_world()

        if self._args.sync:
            settings = self.world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = 1.0 / self._args.frameRate
            self.world.apply_settings(settings)

        SimulationData.set_client(self.client)
        SimulationData.prepare_world(self.world)

        # Wait for the world to be ready
        SimulationData.tick_world()

        map_name = SimulationData.get_map().name.split('/')[-1]
        if map_name not in (town.split('/')[-1], "OpenDriveMap"):
            print("The CARLA server uses the wrong map: {}".format(map_name))
            print("This scenario requires to use map: {}".format(town))
            return False

        return True

    def _load_and_run_scenario(self, config):
        """
        Load and run the scenario given by config
        """
        # OpenADS: every scenario gets its own cleanup, also with several OpenSCENARIO files or routes
        self.finished = False
        result = False
        if not self._load_and_wait_for_world(config.town, config.ego_vehicles):
            self._cleanup()
            return False

        if self._args.agent:
            agent_class_name = self.module_agent.__name__.title().replace('_', '')
            try:
                self.agent_instance = getattr(self.module_agent, agent_class_name)(self._args.agentConfig)
                config.agent = self.agent_instance
            except Exception as e:          # pylint: disable=broad-except
                traceback.print_exc()
                print("Could not setup required agent due to {}".format(e))
                self._cleanup()
                return False

        SimulationData.set_traffic_manager_port(int(self._args.trafficManagerPort))
        tm = self.client.get_trafficmanager(int(self._args.trafficManagerPort))
        tm.set_random_device_seed(int(self._args.trafficManagerSeed))
        if self._args.sync:
            tm.set_synchronous_mode(True)

        # Prepare scenario
        print("Preparing scenario: " + config.name, flush=True)
        try:
            self._prepare_ego_vehicles(config.ego_vehicles)
            self.preexisting_sensor_ids = {sensor.id for sensor in self.world.get_actors().filter('*sensor*')}
            if self._args.openscenarios:
                scenario = OpenScenario(ego_vehicles=self.ego_vehicles,
                                        config=config,
                                        config_file=self._args.openscenarios,
                                        timeout=100000)
            elif self._args.route:
                scenario = RouteScenario(config=config,
                                         debug_mode=self._args.debug)
            elif self._args.openscenario2:
                scenario = OSC2Scenario(ego_vehicles=self.ego_vehicles,
                                        config=config,
                                        osc2_file=self._args.openscenario2,
                                        timeout=100000)
            else:
                scenario_class = self._get_scenario_class_or_fail(config.type)
                scenario = scenario_class(ego_vehicles=self.ego_vehicles,
                                          config=config,
                                          randomize=self._args.randomize,
                                          debug_mode=self._args.debug)
        except Exception as exception:                  # pylint: disable=broad-except
            print("The scenario cannot be loaded")
            traceback.print_exc()
            print(exception)
            self._cleanup()
            return False

        try:
            if self._args.record:
                #recorder_name = "{}/{}/{}.log".format(
                #    os.getenv('SCENARIO_RUNNER_ROOT', "."), self._args.record, config.name)
                recorder_name = "{}/{}.log".format(self._args.record, config.name)
                self.client.start_recorder(recorder_name, True)

            # Load scenario and run it
            self.manager.load_scenario(scenario, self.agent_instance)
            self.manager.run_scenario()

            # Provide outputs if required
            result = self._analyze_scenario(config)

            if ScenarioState.route_action_registered():
                if ScenarioState.route_action_pending():
                    print("Route action result callback not received!")
                    result = False
                else:
                    print("Route action was executed successfully!")

            # Remove all actors, stop the recorder and save all criterias (if needed)
            scenario.remove_all_actors()
            if self._args.record:
                self.client.stop_recorder()
                self._record_criteria(self.manager.scenario.get_criteria(), recorder_name, result)

        except Exception as e:              # pylint: disable=broad-except
            traceback.print_exc()
            print(e)
            result = False
            # OpenADS: do not leave the actors to __del__, the behavior tree's parent links delay it
            # until a garbage collection, when the next scenario may already resolve actors by name
            try:
                scenario.remove_all_actors()
            except RuntimeError:
                pass

        self._cleanup()
        return result

    def _run_scenarios(self):
        """
        Run conventional scenarios (e.g. implemented using the Python API of ScenarioRunner)
        """
        result = False

        # Load the scenario configurations provided in the config file
        scenario_configurations = ScenarioConfigurationParser.parse_scenario_configuration(
            self._args.scenario,
            self._args.configFile)
        if not scenario_configurations:
            print("Configuration for scenario {} cannot be found!".format(self._args.scenario))
            return result

        # Execute each configuration
        for config in scenario_configurations:
            for _ in range(self._args.repetitions):
                result = self._load_and_run_scenario(config)

            self._cleanup()
        return result

    def _run_route(self):
        """
        Run the route scenario
        """
        result = False

        # retrieve routes
        route_configurations = RouteParser.parse_routes_file(self._args.route, self._args.route_id)

        for config in route_configurations:
            for _ in range(self._args.repetitions):
                result = self._load_and_run_scenario(config)

                self._cleanup()
        return result

    def _run_openscenarios(self):
        """
        Run a scenario based on OpenSCENARIO
        """
        result = True
        for openscenario in self._args.openscenarios:
            # Load the scenario configurations provided in the config file
            if not os.path.isfile(openscenario):
                print("OpenSCENARIO file does not exist: {}".format(openscenario))
                self._cleanup()
                return False

            openscenario_params = {}
            if self._args.openscenarioparams is not None:
                for entry in self._args.openscenarioparams.split(','):
                    [key, val] = [m.strip() for m in entry.split(':')]
                    openscenario_params[key] = val
            config = OpenScenarioConfiguration(openscenario, self.client, openscenario_params)

            result = self._load_and_run_scenario(config) and result
            self._cleanup()
        return result

    def _run_osc2(self):
        """
        Run a scenario based on ASAM OpenSCENARIO 2.0.
        https://www.asam.net/static_downloads/public/asam-openscenario/2.0.0/welcome.html
        """
        if not OSC2_SUPPORT:
            print("OpenSCENARIO 2.0 support is unavailable: install antlr4-python3-runtime==4.9.3")
            self._cleanup()
            return False

        # Load the scenario configurations provided in the config file
        if not os.path.isfile(self._args.openscenario2):
            print("File does not exist")
            self._cleanup()
            return False

        config = OSC2ScenarioConfiguration(self._args.openscenario2, self.client)

        result = self._load_and_run_scenario(config)
        self._cleanup()

        return result

    def run(self):
        """
        Run all scenarios according to provided commandline args
        """
        result = True
        if self._args.openscenarios:
            result = self._run_openscenarios()
        elif self._args.route:
            result = self._run_route()
        elif self._args.openscenario2:
            result = self._run_osc2()
        else:
            result = self._run_scenarios()

        print("No more scenarios .... Exiting")
        print("=====================================")
        print("Test result: {}".format("SUCCESS" if result else "FAILURE"))

        return result


def main():
    """
    main function
    """
    description = ("CARLA Scenario Runner: Setup, Run and Evaluate scenarios using CARLA\n"
                   "Current version: " + MIN_CARLA_VERSION)

    # pylint: disable=line-too-long
    parser = argparse.ArgumentParser(description=description,
                                     formatter_class=RawTextHelpFormatter)
    parser.add_argument('-v', '--version', action='version', version='%(prog)s ' + MIN_CARLA_VERSION)
    parser.add_argument('--host', default='127.0.0.1',
                        help='IP of the host server (default: localhost)')
    parser.add_argument('--port', default='2000',
                        help='TCP port to listen to (default: 2000)')
    parser.add_argument('--timeout', default="120.0",
                        help='Set the CARLA client timeout value in seconds')
    parser.add_argument('--trafficManagerPort', default='8000',
                        help='Port to use for the TrafficManager (default: 8000)')
    parser.add_argument('--trafficManagerSeed', default='0',
                        help='Seed used by the TrafficManager (default: 0)')
    parser.add_argument('--sync', action='store_true',
                        help='Forces the simulation to run synchronously')
    parser.add_argument('--passive', action='store_true',
                        help='Never tick the world, only wait for the ticks of another client that is the tick '
                             'master. Not with --sync, --agent, --reloadWorld or --route')
    parser.add_argument('--list', action="store_true", help='List all supported scenarios and exit')
    parser.add_argument('--frameRate', default='20', type=float,
                        help='Frame rate (Hz) to use in \'sync\' mode (default: 20)')

    parser.add_argument(
        '--scenario', help='Name of the scenario to be executed. Use the preposition \'group:\' to run all scenarios of one class, e.g. ControlLoss or FollowLeadingVehicle')
    parser.add_argument('--openscenario', help='Provide an OpenSCENARIO definition')
    parser.add_argument('--openscenarioDirectory', help='Provide a folder with OpenSCENARIO definition(s)')
    parser.add_argument('--openscenarioparams', help='Overwrited for OpenSCENARIO ParameterDeclaration')
    parser.add_argument('--openscenario2', help='Provide an openscenario2 definition')
    parser.add_argument('--route', help='Run a route as a scenario', type=str)
    parser.add_argument('--route-id', help='Run a specific route inside that \'route\' file', default='', type=str)
    parser.add_argument(
        '--agent', help="Agent used to execute the route. Not compatible with non-route-based scenarios.")
    parser.add_argument('--agentConfig', type=str, help="Path to Agent's configuration file", default="")

    parser.add_argument('--output', action="store_true", help='Provide results on stdout')
    parser.add_argument('--file', action="store_true", help='Write results into a txt file')
    parser.add_argument('--junit', action="store_true", help='Write results into a junit file')
    parser.add_argument('--json', action="store_true", help='Write results into a JSON file')
    parser.add_argument('--outputDir', default='', help='Directory for output files (default: this directory)')

    parser.add_argument('--configFile', default=[], action='append',
                        help='Provide additional scenario configurations: a *.xml file, a folder of them, '
                             'or several separated by commas. Repeat the flag to add more.')
    parser.add_argument('--additionalScenario', default=[], action='append',
                        help='Provide additional scenario implementations: a *.py file, a folder of them, '
                             'or several separated by commas. Repeat the flag to add more.')

    parser.add_argument('--debug', action="store_true", help='Run with debug output')
    parser.add_argument('--reloadWorld', action="store_true",
                        help='Reload the CARLA world before starting a scenario (default=True)')
    parser.add_argument('--record', type=str, default='',
                        help='Path were the files will be saved.\nActivates the CARLA recording feature and saves to file all the criteria information.')
    parser.add_argument('--randomize', action="store_true", help='Scenario parameters are randomized')
    parser.add_argument('--repetitions', default=1, type=int, help='Number of scenario executions')
    parser.add_argument('--waitForEgo', action="store_true", help='Connect the scenario to an existing ego vehicle')
    parser.add_argument('--rtFactor', default="1.0", help='Desired realtime factor (if possible) for sync tick')

    arguments = parser.parse_args()
    # pylint: enable=line-too-long

    if OSC2_SUPPORT:
        OSC2Helper.wait_for_ego = arguments.waitForEgo
    elif arguments.openscenario2:
        print("OpenSCENARIO 2.0 support is unavailable: install antlr4-python3-runtime==4.9.3\n\n")
        return 1

    if arguments.list:
        print("Currently the following scenarios are supported:")
        print(*ScenarioConfigurationParser.get_list_of_scenarios(arguments.configFile), sep='\n')
        return 1

    if not arguments.scenario and not arguments.openscenario and not arguments.openscenarioDirectory and not arguments.route and not arguments.openscenario2:
        print("Please specify either a scenario or use the route mode\n\n")
        parser.print_help(sys.stdout)
        return 1

    # OpenADS: all OpenSCENARIO 1.x files of this run, from a single file or a folder; empty in the other modes
    arguments.openscenarios = []
    if arguments.openscenarioDirectory:
        arguments.openscenarios = sorted(
            os.path.join(arguments.openscenarioDirectory, filename)
            for filename in os.listdir(arguments.openscenarioDirectory)
            if filename.endswith(".xosc"))
        if not arguments.openscenarios:
            print("No openscenario-files in directory:")
            print(arguments.openscenarioDirectory)
            return 1
    elif arguments.openscenario:
        arguments.openscenarios = [arguments.openscenario]

    if arguments.route and (arguments.openscenarios or arguments.scenario):
        print("The route mode cannot be used together with a scenario (incl. OpenSCENARIO)'\n\n")
        parser.print_help(sys.stdout)
        return 1

    if arguments.agent and (arguments.openscenarios or arguments.scenario):
        print("Agents are currently only compatible with route scenarios'\n\n")
        parser.print_help(sys.stdout)
        return 1

    if arguments.openscenarioparams and not arguments.openscenarios:
        print("WARN: Ignoring --openscenarioparams when neither --openscenario nor --openscenarioDirectory is specified")

    if arguments.route:
        arguments.reloadWorld = True

    if arguments.agent:
        arguments.sync = True

    if arguments.passive and arguments.sync:
        print("--passive cannot be used together with --sync or --agent: these make this client the tick master\n\n")
        parser.print_help(sys.stdout)
        return 1

    if arguments.passive and arguments.reloadWorld:
        print("--passive cannot be used together with --reloadWorld or --route: loading a map ticks a synchronous "
              "world\n\n")
        parser.print_help(sys.stdout)
        return 1

    scenario_runner = None
    result = True
    try:
        scenario_runner = ScenarioRunner(arguments)
        result = scenario_runner.run()
    except Exception:   # pylint: disable=broad-except
        traceback.print_exc()
        result = False

    finally:
        if scenario_runner is not None:
            scenario_runner.destroy()
            del scenario_runner
    return not result


if __name__ == "__main__":
    sys.exit(main())
