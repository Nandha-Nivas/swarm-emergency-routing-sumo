"""
pso_rerouting.py

Acts as the interface between the simulation and the PSO modules for
conflicting-vehicle rerouting: optimizes and applies alternate routes
for vehicles that conflict with the emergency vehicle's route (as
identified by conflict_manager.py), using Particle Swarm Optimization.

For each conflicting vehicle:
    1. Determine its current (valid, non-internal) edge and its
       destination edge.
    2. Generate a diverse pool of candidate alternate routes via
       route_generator.py (no Dijkstra, no P-Median, no Genetic
       Algorithm).
    3. Prefer candidates that do NOT overlap the emergency route at
       all, when at least one such candidate exists in the generated
       pool.
    4. Use PSO (via pso_core.PSOEngine) with the shared fitness
       formula to select the best candidate from that pool.
    5. Apply the chosen route via traci.vehicle.setRoute().
"""

import traci

import distance_utils
from route_generator import RouteGenerator
from pso_core import PSOEngine


class VehicleRerouter:
    """
    Generates and applies PSO-optimized alternate routes for vehicles
    conflicting with the emergency vehicle's route.
    """

    def __init__(self, net):
        """
        Parameters:
            net : sumolib network object (already loaded)
        """
        self.net = net
        self.route_generator = RouteGenerator(net)

    # ------------------------------------------------------------
    # Vehicle state accessors
    # ------------------------------------------------------------

    @staticmethod
    def get_vehicle_destination(vehicle_id):
        """
        Return a vehicle's final destination edge (last edge of its
        currently assigned route).

        Parameters:
            vehicle_id : str

        Returns:
            str (edge ID) or None if unavailable
        """
        try:
            route = traci.vehicle.getRoute(vehicle_id)

            if len(route) == 0:
                return None

            return route[-1]

        except Exception:
            return None

    # ------------------------------------------------------------
    # PSO-based alternate route selection
    # ------------------------------------------------------------

    def find_best_alternate_route(self, vehicle_id, emergency_route, verbose=False):
        """
        Generate candidate alternate routes for a conflicting vehicle
        and use PSO to select the fittest one. Candidates that do not
        overlap the emergency route at all are preferred; if none
        exist, PSO falls back to optimizing across all candidates.

        Parameters:
            vehicle_id       : str
            emergency_route  : list of edge ID strings
            verbose          : bool, forwarded to PSOEngine.optimize()

        Returns:
            tuple (best_route, best_fitness, execution_time)
            best_route will be None if no valid candidate was found.
        """
        current_edge = distance_utils.get_reroutable_edge(vehicle_id)
        destination_edge = self.get_vehicle_destination(vehicle_id)

        if current_edge is None or destination_edge is None:
            return None, float("inf"), 0.0

        candidate_routes = self.route_generator.generate_candidate_routes(
            current_edge,
            destination_edge
        )

        if len(candidate_routes) == 0:
            return None, float("inf"), 0.0

        emergency_route_set = set(emergency_route)

        non_conflicting_routes = [
            route
            for route in candidate_routes
            if len(set(route) & emergency_route_set) == 0
        ]

        candidate_pool = (
            non_conflicting_routes
            if len(non_conflicting_routes) > 0
            else candidate_routes
        )

        def fitness_function(index):
            return distance_utils.calculate_route_fitness(
                self.net,
                candidate_pool[index]
            )

        engine = PSOEngine()

        best_index, best_fitness, execution_time = engine.optimize(
            fitness_function=fitness_function,
            num_candidates=len(candidate_pool),
            verbose=verbose,
        )

        best_route = (
            candidate_pool[best_index]
            if best_index is not None
            else None
        )

        return best_route, best_fitness, execution_time

    # ------------------------------------------------------------
    # Applying reroutes
    # ------------------------------------------------------------

    def reroute_vehicle(self, vehicle_id, emergency_route):
        """
        Find and apply the best alternate route for a single
        conflicting vehicle.

        Parameters:
            vehicle_id       : str
            emergency_route  : list of edge ID strings

        Returns:
            bool, True if the vehicle was successfully rerouted
        """
        best_route, _, _ = self.find_best_alternate_route(
            vehicle_id,
            emergency_route
        )

        if best_route is None:
            return False

        try:
            traci.vehicle.setRoute(vehicle_id, best_route)
            return True

        except Exception as error:
            print(f"Failed to reroute vehicle {vehicle_id}: {error}")
            return False

    def reroute_conflicting_vehicles(
            self,
            conflicting_vehicle_ids,
            emergency_route):
        """
        Attempt to reroute every vehicle in conflicting_vehicle_ids.

        Parameters:
            conflicting_vehicle_ids : list of str
            emergency_route         : list of edge ID strings

        Returns:
            list of str, vehicle IDs that were successfully rerouted
        """
        successfully_rerouted = []

        for vehicle_id in conflicting_vehicle_ids:

            success = self.reroute_vehicle(vehicle_id, emergency_route)

            if success:
                successfully_rerouted.append(vehicle_id)

        return successfully_rerouted


if __name__ == "__main__":

    print("pso_rerouting.py loaded successfully.")
    print(
        "This module requires an active TraCI connection and a "
        "loaded sumolib network to run; import and use "
        "VehicleRerouter from within the simulation."
    )
