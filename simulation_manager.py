"""
simulation_manager.py

Controls the simulation loop end to end:

    Source/Destination Edge
        -> Generate Candidate Routes (route_generator.py)
        -> PSO Optimizes Emergency Route
        -> Emergency Vehicle Starts Moving
        -> Main Simulation Loop
               -> Detect Conflicting Vehicles
               -> Generate Candidate Alternate Routes
               -> PSO Optimizes Alternate Routes
               -> Apply Rerouting
               -> Periodic Emergency Route Re-Optimization
        -> Simulation Results (mandatory report format)
        -> SUMO closes automatically (traci.close())

This module wires together every other component but does not itself
implement any routing, scoring, or optimization logic. There is NO
Dijkstra, NO A*, NO P-Median, and NO Genetic Algorithm anywhere in
this project - PSO is the only optimization algorithm used.

IMPORTANT RE-OPTIMIZATION SAFETY POLICY
----------------------------------------
Periodic re-optimization of the emergency vehicle's route (triggered
every config.EMERGENCY_ROUTE_REOPTIMIZATION_INTERVAL steps) only
applies a newly PSO-optimized route if its RAW travel time
(distance_utils.route_travel_time) is strictly better than simply
continuing on the current remaining route.

This is deliberately NOT compared using the composite, edge-count-
scaled fitness formula (distance_utils.calculate_route_fitness): that
scaling is fair when ranking multiple candidates generated in the same
batch (all sharing the same start and end edges), but was found during
development to be an unreliable basis for comparing two routes
computed at DIFFERENT points in the trip, with different remaining
lengths - using it for that comparison caused the vehicle to
repeatedly accept "improvements" that did not actually reduce real
travel time, leading to non-arrival. Raw travel time does not have
this artifact and is used for the accept/reject decision instead.
"""

import traci
import sumolib

import config
import distance_utils
from emergency_controller import EmergencyVehicleController
from pso_optimizer import EmergencyRouteOptimizer
from conflict_manager import ConflictManager
from pso_rerouting import VehicleRerouter


class SimulationManager:
    """
    Coordinates the entire emergency vehicle routing simulation.
    """

    def __init__(self):

        self.net = sumolib.net.readNet(config.NET_FILE)

        self.route_optimizer = EmergencyRouteOptimizer(self.net)
        self.emergency = EmergencyVehicleController(self.net)
        self.rerouter = VehicleRerouter(self.net)

        # Created once the emergency vehicle exists, since it needs
        # the emergency vehicle's ID.
        self.conflict_manager = None

        self.step = 0

        self.source_edge = None
        self.destination_edge = None

        # Vehicle IDs successfully rerouted over the whole run (a
        # set, so each vehicle is only ever counted once).
        self.rerouted_vehicle_ids = set()

        # --- PSO performance tracking (emergency vehicle's own
        # optimization runs only, not the separate PSO runs used to
        # reroute conflicting vehicles). ---
        self.pso_particles = config.PSO_PARTICLE_COUNT
        self.pso_iterations = config.PSO_MAX_ITERATIONS
        self.pso_inertia_weight = config.PSO_INERTIA_WEIGHT
        self.pso_cognitive_coefficient = config.PSO_COGNITIVE_COEFFICIENT
        self.pso_social_coefficient = config.PSO_SOCIAL_COEFFICIENT
        self.latest_emergency_best_fitness = float("inf")
        self.total_emergency_execution_time = 0.0

        # --- Live congestion sampling, for the "Average Congestion
        # Index" statistic. ---
        self.congestion_samples = []

    # ------------------------------------------------------------
    # SUMO / TraCI lifecycle
    # ------------------------------------------------------------

    @staticmethod
    def _get_sumo_binary():
        """
        Returns:
            str, "sumo-gui" or "sumo" depending on config.USE_SUMO_GUI
        """
        return "sumo-gui" if config.USE_SUMO_GUI else "sumo"

    def start_traci(self):
        """
        Launch SUMO (GUI or headless, per config) and connect TraCI
        using the project's .sumocfg file.
        """
        traci.start([
            self._get_sumo_binary(),
            "-c",
            config.SUMO_CFG_FILE,
        ])

    # ------------------------------------------------------------
    # Setup phase: vehicle creation, PSO route optimization
    # ------------------------------------------------------------

    def setup_emergency_vehicle(self, source_edge, destination_edge):
        """
        Create the dedicated emergency vehicle, then use PSO to
        optimize its route over the candidate search space generated
        by route_generator.py, and apply the result.

        Parameters:
            source_edge      : str
            destination_edge : str

        Returns:
            bool, True if setup succeeded and the simulation can
            proceed
        """
        self.source_edge = source_edge
        self.destination_edge = destination_edge

        created = self.emergency.create_vehicle(
            source_edge,
            destination_edge
        )

        if not created:
            return False

        optimization_result = self.route_optimizer.optimize(
            source_edge,
            destination_edge
        )

        self._record_emergency_pso_run(optimization_result)

        if optimization_result["best_route"] is not None:
            self.emergency.apply_route(optimization_result["best_route"])
            self.latest_emergency_best_fitness = optimization_result[
                "best_fitness"
            ]

        self.conflict_manager = ConflictManager(self.emergency.vehicle_id)

        return True

    def _record_emergency_pso_run(self, optimization_result):
        """
        Update PSO performance tracking fields after any emergency
        route optimization run (initial or periodic re-optimization).

        Parameters:
            optimization_result : dict, as returned by
                                   EmergencyRouteOptimizer.optimize()
        """
        self.pso_particles = optimization_result["particles"]
        self.pso_iterations = optimization_result["iterations"]
        self.pso_inertia_weight = optimization_result["inertia_weight"]
        self.pso_cognitive_coefficient = optimization_result[
            "cognitive_coefficient"
        ]
        self.pso_social_coefficient = optimization_result[
            "social_coefficient"
        ]
        self.total_emergency_execution_time += optimization_result[
            "execution_time"
        ]

    # ------------------------------------------------------------
    # Main simulation loop
    # ------------------------------------------------------------

    def _process_conflicts(self):
        """
        Run one conflict-detection-and-rerouting cycle: find vehicles
        conflicting with the emergency vehicle's current route, and
        attempt to reroute them via PSO. Also samples the emergency
        route's live congestion for the "Average Congestion Index"
        statistic.
        """
        emergency_route = self.emergency.get_current_route()

        if len(emergency_route) == 0:
            return

        self.congestion_samples.append(
            distance_utils.route_congestion(emergency_route)
        )

        conflicting_vehicle_ids = self.conflict_manager.detect_conflicts()

        if len(conflicting_vehicle_ids) == 0:
            return

        resolved_vehicle_ids = self.rerouter.reroute_conflicting_vehicles(
            conflicting_vehicle_ids,
            emergency_route
        )

        for vehicle_id in resolved_vehicle_ids:
            self.conflict_manager.mark_resolved(vehicle_id)
            self.rerouted_vehicle_ids.add(vehicle_id)

    def _process_emergency_reoptimization(self):
        """
        Periodically re-optimize the emergency vehicle's remaining
        route using PSO. A re-optimized route is only applied if its
        RAW travel time is strictly better than simply continuing on
        the route already in progress (see module docstring for why
        this uses raw travel time rather than the composite fitness).
        """
        current_edge = self.emergency.get_current_position_edge()

        if current_edge is None or current_edge == self.destination_edge:
            return

        remaining_route = self.emergency.get_remaining_route()

        current_travel_time = distance_utils.route_travel_time(
            self.net,
            remaining_route
        )

        reoptimization_result = self.route_optimizer.optimize(
            current_edge,
            self.destination_edge
        )

        self._record_emergency_pso_run(reoptimization_result)

        if reoptimization_result["best_route"] is None:
            return

        new_travel_time = distance_utils.route_travel_time(
            self.net,
            reoptimization_result["best_route"]
        )

        if new_travel_time < current_travel_time:

            applied = self.emergency.apply_route(
                reoptimization_result["best_route"]
            )

            if applied:
                self.latest_emergency_best_fitness = reoptimization_result[
                    "best_fitness"
                ]

    def run_main_loop(self):
        """
        Run the simulation until the emergency vehicle arrives at its
        destination, the network empties out, or the configured
        maximum step count is reached - whichever happens first.
        """
        while (
            traci.simulation.getMinExpectedNumber() > 0
            and self.step < config.MAX_SIMULATION_STEPS
            and not self.emergency.has_finished
        ):

            traci.simulationStep()

            self.emergency.configure_if_ready(self.step)
            self.emergency.check_arrival(self.step)

            if self.emergency.is_inserted and not self.emergency.has_finished:

                if self.step % config.CONFLICT_CHECK_INTERVAL == 0:
                    self._process_conflicts()

                if self.emergency.should_reoptimize(self.step):
                    self._process_emergency_reoptimization()

            self.step += 1

    # ------------------------------------------------------------
    # Results / statistics
    # ------------------------------------------------------------

    def _get_average_congestion_index(self):
        """
        Returns:
            float, the mean of all live congestion samples taken
            during the run (0.0 if none were taken).
        """
        if len(self.congestion_samples) == 0:
            return 0.0

        return sum(self.congestion_samples) / len(self.congestion_samples)

    def _get_best_fitness_for_report(self):
        """
        Returns:
            float, the fitness of the currently-applied emergency
            route (the most recent successful optimization or
            re-optimization).
        """
        if self.latest_emergency_best_fitness == float("inf"):
            return 0.0

        return self.latest_emergency_best_fitness

    def print_results(self):
        """
        Print the final simulation statistics in the exact mandatory
        format specified for this project.
        """
        travel_distance = self.emergency.get_travel_distance()
        travel_time = self.emergency.get_elapsed_travel_time(self.step)
        average_speed = self.emergency.get_average_speed(self.step)
        route_nodes = self.emergency.get_route_node_count()
        selected_route = self.emergency.get_current_route()

        conflicts_detected = (
            self.conflict_manager.total_conflicts_detected
            if self.conflict_manager is not None
            else 0
        )

        separator = "=" * config.REPORT_SEPARATOR_WIDTH

        print(f"\n{separator}")
        print(f"Optimization Algorithm : {config.OPTIMIZATION_ALGORITHM_NAME}")
        print(f"Emergency Vehicle ID : {self.emergency.vehicle_id}")
        print(f"Source Edge : {self.source_edge}")
        print(f"Destination Edge : {self.destination_edge}")
        print("Selected Route :")
        print(f"{selected_route}")
        print(f"Travel Distance (m) : {round(travel_distance, 2)}")
        print(f"Travel Time (s) : {round(travel_time, 2)}")
        print(f"Route Nodes Traversed : {route_nodes}")
        print(f"Average Speed (m/s) : {round(average_speed, 2)}")
        print(f"Conflicts Detected : {conflicts_detected}")
        print(f"Vehicles Rerouted : {len(self.rerouted_vehicle_ids)}")
        print(
            f"Average Congestion Index : "
            f"{round(self._get_average_congestion_index(), 2)}"
        )
        print(
            f"Emergency Route Re-Optimizations : "
            f"{self.emergency.get_reoptimization_count()}"
        )
        print(f"Particles : {self.pso_particles}")
        print(f"Iterations : {self.pso_iterations}")
        print(f"Best Fitness : {round(self._get_best_fitness_for_report(), 4)}")
        print(f"Inertia Weight (w) : {self.pso_inertia_weight}")
        print(f"Cognitive Coefficient (c1) : {self.pso_cognitive_coefficient}")
        print(f"Social Coefficient (c2) : {self.pso_social_coefficient}")
        print(
            f"Execution Time (s) : "
            f"{round(self.total_emergency_execution_time, 2)}"
        )
        print(f"Simulation Steps : {self.step}")
        print(f"{separator}\n")

    # ------------------------------------------------------------
    # Full run
    # ------------------------------------------------------------

    def close(self):
        """
        Close the TraCI connection (and the SUMO process/GUI along
        with it), if it is still open.
        """
        try:
            traci.close()
        except Exception:
            pass

    def run(self, source_edge, destination_edge):
        """
        Run the complete pipeline end to end: start SUMO, set up the
        emergency vehicle, run the simulation loop, print results,
        and close SUMO automatically.

        Parameters:
            source_edge      : str
            destination_edge : str
        """
        self.start_traci()

        setup_succeeded = self.setup_emergency_vehicle(
            source_edge,
            destination_edge
        )

        if not setup_succeeded:
            print(
                "Failed to set up the emergency vehicle. Please "
                "verify that the source and destination edges exist "
                "and that a valid route connects them."
            )
            self.close()
            return

        self.run_main_loop()
        self.print_results()
        self.close()


if __name__ == "__main__":

    print("simulation_manager.py loaded successfully.")
    print(
        "This module is intended to be driven by main.py, which "
        "collects the source/destination edges from the user."
    )
