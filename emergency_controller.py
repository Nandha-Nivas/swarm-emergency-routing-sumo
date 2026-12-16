"""
emergency_controller.py

Creates and monitors the dedicated emergency vehicle (emergency_0):
    - Creation, with an initial baseline route (source -> destination).
    - Visual/behavioral configuration (vClass, color, speed factor).
    - GUI tracking (when running with sumo-gui).
    - Applying a PSO-optimized route once pso_optimizer.py has
      computed one - both the initial route and any subsequent
      periodic re-optimizations during transit.
    - Arrival detection, so the simulation manager knows when to stop.
    - Travel statistics: distance, elapsed time, average speed, and
      distinct route nodes traversed.

This module does NOT perform route optimization itself; that is the
responsibility of pso_optimizer.py. This module only creates, applies,
tracks, and reports on the emergency vehicle.
"""

import traci

import config
import distance_utils


class EmergencyVehicleController:
    """
    Controls the dedicated emergency vehicle throughout the
    simulation.
    """

    def __init__(self, net):
        """
        Parameters:
            net : sumolib network object (already loaded)
        """
        self.net = net

        self.vehicle_id = config.EMERGENCY_VEHICLE_ID

        self.source_edge = None
        self.destination_edge = None
        self.current_route = []

        self.is_inserted = False
        self.is_configured = False
        self.has_finished = False

        # Simulation step at which the vehicle was inserted, used to
        # compute total elapsed travel time at arrival.
        self.insertion_step = None
        self.arrival_step = None

        # Number of times the emergency route has been (re-)optimized
        # and successfully applied - the initial optimization at
        # insertion counts as the first one, and every subsequent
        # periodic re-optimization during transit increments this
        # further. Reported as "Emergency Route Re-Optimizations".
        self.reoptimization_count = 0

        # Cache of the most recently observed LIVE travel distance
        # (from traci.vehicle.getDistance()), updated opportunistically
        # every time get_travel_distance() succeeds. This is used as
        # the post-arrival fallback instead of re-deriving distance
        # from self.current_route, because periodic re-optimization
        # can replace self.current_route with a much shorter
        # "remaining route" segment partway through the trip -
        # falling back to that would badly underestimate total
        # distance traveled once the vehicle is no longer queryable.
        self.cached_travel_distance = 0.0

    # ------------------------------------------------------------
    # Creation
    # ------------------------------------------------------------

    def create_vehicle(self, source_edge, destination_edge):
        """
        Create the dedicated emergency vehicle with an initial
        baseline route (direct source -> destination, via
        traci.simulation.findRoute()). This baseline is later
        replaced by apply_route() once PSO has optimized it.

        Parameters:
            source_edge      : str
            destination_edge : str

        Returns:
            bool, True if the vehicle was successfully created
        """
        self.source_edge = source_edge
        self.destination_edge = destination_edge

        baseline_route = distance_utils.find_route_leg(
            source_edge,
            destination_edge
        )

        if baseline_route is None:
            print(
                "Could not find any route between the given source "
                "and destination edges."
            )
            return False

        self.current_route = baseline_route

        route_id = f"{self.vehicle_id}_route"

        try:
            traci.route.add(route_id, baseline_route)
        except Exception as error:
            print(f"Failed to register emergency route: {error}")
            return False

        try:
            traci.vehicle.add(
                self.vehicle_id,
                route_id,
                typeID=config.EMERGENCY_VEHICLE_BASE_TYPE,
                depart=config.EMERGENCY_VEHICLE_DEPART_TIME,
            )
        except Exception as error:
            print(f"Failed to add emergency vehicle: {error}")
            return False

        self.is_inserted = True

        return True

    # ------------------------------------------------------------
    # Appearance / behavior configuration
    # ------------------------------------------------------------

    def configure_if_ready(self, current_step):
        """
        Apply emergency vehicle class, color, and speed factor as
        soon as the vehicle actually appears in the simulation
        (traci.vehicle.add() schedules insertion; the vehicle may not
        be queryable via most setters until it has physically
        departed). Also enables GUI tracking. Safe to call every
        simulation step; it is a no-op once configuration has
        already succeeded.

        Parameters:
            current_step : int, current simulation step number
        """
        if not self.is_inserted or self.is_configured:
            return

        try:
            active_vehicles = traci.vehicle.getIDList()
        except Exception:
            return

        if self.vehicle_id not in active_vehicles:
            return

        try:
            traci.vehicle.setVehicleClass(
                self.vehicle_id,
                config.EMERGENCY_VEHICLE_CLASS
            )

            traci.vehicle.setColor(
                self.vehicle_id,
                config.EMERGENCY_VEHICLE_COLOR
            )

            traci.vehicle.setSpeedFactor(
                self.vehicle_id,
                config.EMERGENCY_VEHICLE_SPEED_FACTOR
            )

            if config.USE_SUMO_GUI:
                try:
                    traci.gui.trackVehicle(
                        config.GUI_VIEW_NAME,
                        self.vehicle_id
                    )
                except Exception as gui_error:
                    print(f"GUI tracking could not be enabled: {gui_error}")

            self.is_configured = True
            self.insertion_step = current_step

            print(f"Emergency vehicle '{self.vehicle_id}' configured.")

        except Exception as error:
            print(f"Emergency vehicle configuration failed: {error}")

    # ------------------------------------------------------------
    # Applying the PSO-optimized route
    # ------------------------------------------------------------

    def apply_route(self, route):
        """
        Replace the emergency vehicle's current route with a new
        PSO-optimized route. Every successful call - the initial
        optimization at insertion as well as any later periodic
        re-optimization during transit - increments
        reoptimization_count.

        Parameters:
            route : list of edge ID strings

        Returns:
            bool, True if the route was successfully applied
        """
        if route is None or len(route) == 0:
            return False

        try:
            traci.vehicle.setRoute(self.vehicle_id, route)
            self.current_route = list(route)
            self.reoptimization_count += 1
            return True

        except Exception as error:
            print(f"Failed to apply optimized emergency route: {error}")
            return False

    # ------------------------------------------------------------
    # Periodic re-optimization support
    # ------------------------------------------------------------

    def should_reoptimize(self, current_step):
        """
        Determine whether it is time to re-run PSO on the emergency
        vehicle's remaining route, based on
        config.EMERGENCY_ROUTE_REOPTIMIZATION_INTERVAL. The actual
        re-optimization (calling pso_optimizer.py and then
        apply_route()) is orchestrated by simulation_manager.py.

        Parameters:
            current_step : int, current simulation step number

        Returns:
            bool
        """
        if self.has_finished or not self.is_configured:
            return False

        if current_step <= 0:
            return False

        return (
            current_step % config.EMERGENCY_ROUTE_REOPTIMIZATION_INTERVAL == 0
        )

    def get_current_position_edge(self):
        """
        Return the emergency vehicle's current, non-internal edge -
        the correct starting point for a fresh route computation
        during a periodic re-optimization.

        Returns:
            str (edge ID) or None if unavailable
        """
        return distance_utils.get_reroutable_edge(self.vehicle_id)

    def get_remaining_route(self):
        """
        Return only the portion of the currently assigned route that
        still lies AHEAD of the vehicle (from its current route index
        onward). Used by the simulation manager to fairly compare a
        freshly re-optimized candidate route's fitness against the
        fitness of simply continuing on the existing route, before
        deciding whether a re-optimization is actually worth applying
        (this prevents repeatedly swapping to an equally-good-or-worse
        route, which can otherwise cause the vehicle to oscillate
        instead of making steady progress).

        Returns:
            list of edge ID strings (empty list if unavailable)
        """
        try:
            route = traci.vehicle.getRoute(self.vehicle_id)
            route_index = traci.vehicle.getRouteIndex(self.vehicle_id)
            return list(route[route_index:])
        except Exception:
            return list(self.current_route)

    # ------------------------------------------------------------
    # Arrival detection
    # ------------------------------------------------------------

    def check_arrival(self, current_step):
        """
        Check whether the emergency vehicle has arrived at its
        destination during the current simulation step. Should be
        called once per simulation step, after traci.simulationStep().

        Also opportunistically refreshes the cached live travel
        distance on every call (while the vehicle is still
        queryable), since the vehicle can become unqueryable via
        TraCI in the very same step it is reported as arrived -
        refreshing only after detecting arrival would already be too
        late.

        Parameters:
            current_step : int, current simulation step number

        Returns:
            bool, True if the emergency vehicle has just arrived
        """
        if self.has_finished:
            return True

        # Refresh the distance cache while the vehicle is still
        # queryable (see docstring above for why this must happen
        # BEFORE checking the arrived-vehicles list).
        self.get_travel_distance()

        try:
            arrived_vehicles = traci.simulation.getArrivedIDList()
        except Exception:
            return False

        if self.vehicle_id in arrived_vehicles:
            self.has_finished = True
            self.arrival_step = current_step
            return True

        return False

    # ------------------------------------------------------------
    # Live state / statistics accessors
    # ------------------------------------------------------------

    def get_current_route(self):
        """
        Returns:
            list of edge ID strings, the vehicle's currently assigned
            route (live from TraCI if available, otherwise the last
            known route).
        """
        try:
            return list(traci.vehicle.getRoute(self.vehicle_id))
        except Exception:
            return self.current_route

    def get_travel_distance(self):
        """
        Returns:
            float, total distance traveled so far by the emergency
            vehicle (meters). While the vehicle is still active, this
            reads the live value from TraCI and caches it. Once the
            vehicle is no longer queryable (e.g. it has already
            arrived and been removed from the simulation), the last
            cached live value is returned - NOT a distance re-derived
            from self.current_route, since periodic re-optimization
            may have replaced that with a much shorter "remaining
            route" segment partway through the trip.
        """
        try:
            distance = traci.vehicle.getDistance(self.vehicle_id)
            self.cached_travel_distance = distance
            return distance
        except Exception:
            return self.cached_travel_distance

    def get_elapsed_travel_time(self, current_step):
        """
        Parameters:
            current_step : int, current simulation step number

        Returns:
            float (seconds), elapsed time since the vehicle was
            configured/inserted. Returns 0.0 if the vehicle has not
            been inserted yet.
        """
        if self.insertion_step is None:
            return 0.0

        end_step = (
            self.arrival_step
            if self.arrival_step is not None
            else current_step
        )

        return (end_step - self.insertion_step) * config.STEP_LENGTH

    def get_average_speed(self, current_step):
        """
        Compute the emergency vehicle's average speed over its whole
        journey so far (or its complete journey, if it has arrived).

        Parameters:
            current_step : int, current simulation step number

        Returns:
            float (meters/second), 0.0 if elapsed time is zero
        """
        elapsed_time = self.get_elapsed_travel_time(current_step)

        if elapsed_time <= 0:
            return 0.0

        return self.get_travel_distance() / elapsed_time

    def get_route_node_count(self):
        """
        Count the number of distinct junctions ("nodes") traversed by
        the emergency vehicle's currently assigned route. Used for
        the "Route Nodes Traversed" reporting statistic.

        Returns:
            int
        """
        return distance_utils.count_route_nodes(
            self.net,
            self.get_current_route()
        )

    def get_reoptimization_count(self):
        """
        Returns:
            int, total number of times the emergency route has been
            (re-)optimized and successfully applied so far.
        """
        return self.reoptimization_count


if __name__ == "__main__":

    print("emergency_controller.py loaded successfully.")
    print(
        "This module requires an active TraCI connection and a "
        "loaded sumolib network to run; import and use "
        "EmergencyVehicleController from within the simulation."
    )
