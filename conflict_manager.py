"""
conflict_manager.py

Detects vehicles whose current route shares edges with the emergency
vehicle's route ("conflicting" vehicles), so they can be handed off to
pso_rerouting.py for PSO-based rerouting.

Once a vehicle has been successfully rerouted away from the emergency
corridor, it is remembered internally and excluded from future
conflict scans in the same simulation run, so it is not repeatedly
flagged/re-optimized every step (and so "Vehicles Rerouted" statistics
count each vehicle only once).
"""

import traci

import config


class ConflictManager:
    """
    Detects vehicles conflicting with the emergency vehicle's route.
    """

    def __init__(self, emergency_vehicle_id, min_shared_edges=None):
        """
        Parameters:
            emergency_vehicle_id : str
            min_shared_edges     : int, minimum number of shared
                                    edges required to flag a conflict.
                                    Defaults to
                                    config.CONFLICT_MIN_SHARED_EDGES.
        """
        self.emergency_vehicle_id = emergency_vehicle_id

        self.min_shared_edges = (
            min_shared_edges
            if min_shared_edges is not None
            else config.CONFLICT_MIN_SHARED_EDGES
        )

        # Vehicle IDs that have already been rerouted and resolved;
        # excluded from further conflict scans.
        self.resolved_vehicles = set()

        # Running count of distinct conflicts ever detected (for
        # final statistics reporting).
        self.total_conflicts_detected = 0

    # ------------------------------------------------------------
    # Route accessors
    # ------------------------------------------------------------

    def get_emergency_route(self):
        """
        Return the emergency vehicle's current route.

        Returns:
            list of edge ID strings (empty list if unavailable)
        """
        try:
            return list(traci.vehicle.getRoute(self.emergency_vehicle_id))
        except Exception:
            return []

    @staticmethod
    def get_vehicle_route(vehicle_id):
        """
        Return a vehicle's current route.

        Parameters:
            vehicle_id : str

        Returns:
            list of edge ID strings (empty list if unavailable)
        """
        try:
            return list(traci.vehicle.getRoute(vehicle_id))
        except Exception:
            return []

    # ------------------------------------------------------------
    # Conflict logic
    # ------------------------------------------------------------

    def count_shared_edges(self, vehicle_route, emergency_route):
        """
        Count how many edges a vehicle's route shares with the
        emergency vehicle's route.

        Parameters:
            vehicle_route    : list of edge ID strings
            emergency_route  : list of edge ID strings

        Returns:
            int
        """
        return len(set(vehicle_route) & set(emergency_route))

    def has_conflict(self, vehicle_route, emergency_route):
        """
        Determine whether a vehicle's route conflicts with the
        emergency vehicle's route.

        Parameters:
            vehicle_route    : list of edge ID strings
            emergency_route  : list of edge ID strings

        Returns:
            bool
        """
        shared_count = self.count_shared_edges(
            vehicle_route,
            emergency_route
        )

        return shared_count >= self.min_shared_edges

    def detect_conflicts(self):
        """
        Scan every vehicle currently present in the simulation and
        return the IDs of those conflicting with the emergency
        vehicle's route. The emergency vehicle itself and any
        previously-resolved vehicles are excluded.

        Returns:
            list of vehicle ID strings currently in conflict
        """
        emergency_route = self.get_emergency_route()

        if len(emergency_route) == 0:
            return []

        emergency_route_set = set(emergency_route)

        conflicting_vehicles = []

        try:
            all_vehicle_ids = traci.vehicle.getIDList()
        except Exception:
            return []

        for vehicle_id in all_vehicle_ids:

            if vehicle_id == self.emergency_vehicle_id:
                continue

            if vehicle_id in self.resolved_vehicles:
                continue

            vehicle_route = self.get_vehicle_route(vehicle_id)

            if len(vehicle_route) == 0:
                continue

            shared_count = len(
                emergency_route_set & set(vehicle_route)
            )

            if shared_count >= self.min_shared_edges:
                conflicting_vehicles.append(vehicle_id)

        self.total_conflicts_detected += len(conflicting_vehicles)

        return conflicting_vehicles

    # ------------------------------------------------------------
    # Resolution tracking
    # ------------------------------------------------------------

    def mark_resolved(self, vehicle_id):
        """
        Mark a vehicle as resolved (successfully rerouted), excluding
        it from future conflict scans in this simulation run.

        Parameters:
            vehicle_id : str
        """
        self.resolved_vehicles.add(vehicle_id)

    def get_resolved_count(self):
        """
        Returns:
            int, number of distinct vehicles resolved so far
        """
        return len(self.resolved_vehicles)


if __name__ == "__main__":

    print("conflict_manager.py loaded successfully.")
    print(
        "This module requires an active TraCI connection to run; "
        "import and use ConflictManager from within the simulation."
    )
