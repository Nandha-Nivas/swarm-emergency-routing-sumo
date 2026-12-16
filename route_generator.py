"""
route_generator.py

Generates valid candidate routes directly from the SUMO road network,
forming the feasible search space that pso_optimizer.py and
pso_rerouting.py optimize over using Particle Swarm Optimization.

There is NO Dijkstra, NO A*, NO P-Median / Corridor Facility
Selection, and NO Genetic Algorithm anywhere in this module. The only
network query used is traci.simulation.findRoute(), which is SUMO's
own routing utility for stitching together a valid sequence of edges
between two points - it is used here purely as a network query (the
same way a GPS unit queries "is there a road connecting A and B"), not
as an optimizer. The actual OPTIMIZATION over the resulting candidate
routes is performed exclusively by PSO (pso_core.py).

Each candidate route follows the required particle structure:
    Source -> Intermediate Edges (if applicable) -> Destination
"""

import random

import config
import distance_utils


class RouteGenerator:
    """
    Generates a diverse, feasible set of candidate routes between two
    edges, for PSO to evaluate and optimize over.
    """

    def __init__(self, net):
        """
        Parameters:
            net : sumolib network object (already loaded)
        """
        self.net = net

    # ------------------------------------------------------------
    # Intermediate waypoint discovery
    # ------------------------------------------------------------

    def _discover_nearby_edges(self, from_edge, max_count):
        """
        Discover candidate intermediate waypoint edges near
        from_edge, by exploring one and two hops downstream through
        the network graph. Non-congested edges (per
        config.CONGESTION_THRESHOLD) are prioritized first, so the
        feasible search space PSO evaluates leans toward genuinely
        usable detours rather than edges already jammed with traffic.

        Parameters:
            from_edge : str
            max_count : int, maximum number of edges to return

        Returns:
            list of edge ID strings, length <= max_count
        """
        edge = distance_utils.safe_get_edge(self.net, from_edge)

        if edge is None:
            return []

        discovered = []

        try:
            one_hop_edges = list(edge.getOutgoing().keys())
        except Exception:
            one_hop_edges = []

        for next_edge in one_hop_edges:

            next_id = next_edge.getID()

            if next_id.startswith(":"):
                continue

            discovered.append(next_id)

            try:
                two_hop_edges = list(next_edge.getOutgoing().keys())
            except Exception:
                two_hop_edges = []

            for second_edge in two_hop_edges:

                second_id = second_edge.getID()

                if not second_id.startswith(":"):
                    discovered.append(second_id)

        # De-duplicate while preserving discovery order.
        seen = set()
        unique_discovered = []

        for edge_id in discovered:
            if edge_id not in seen:
                seen.add(edge_id)
                unique_discovered.append(edge_id)

        # Prioritize non-congested edges first (config.CONGESTION_
        # THRESHOLD gives this a real effect on the search space),
        # while still keeping congested ones available as a fallback.
        non_congested = [
            edge_id for edge_id in unique_discovered
            if not distance_utils.is_edge_congested(edge_id)
        ]
        congested = [
            edge_id for edge_id in unique_discovered
            if distance_utils.is_edge_congested(edge_id)
        ]

        random.shuffle(non_congested)
        random.shuffle(congested)

        prioritized = non_congested + congested

        return prioritized[:max_count]

    @staticmethod
    def _contains_uturn(route_edges):
        """
        Detect whether a route contains an immediate U-turn: one edge
        directly followed by its own reverse-direction counterpart
        (e.g. edge "123" immediately followed by edge "-123", or vice
        versa). This pattern can occur when build_multi_leg_route()
        stitches together legs through a poorly-positioned
        intermediate waypoint - it is always a wasteful artifact, never
        a genuinely efficient route, so candidates containing it are
        rejected before being handed to PSO.

        Parameters:
            route_edges : list of edge ID strings

        Returns:
            bool, True if an immediate U-turn is present
        """
        for index in range(len(route_edges) - 1):

            current_edge = route_edges[index]
            next_edge = route_edges[index + 1]

            if current_edge == next_edge:
                continue

            if current_edge.lstrip("-") == next_edge.lstrip("-"):
                return True

        return False

    # ------------------------------------------------------------
    # Candidate route generation
    # ------------------------------------------------------------

    def generate_candidate_routes(
            self,
            source_edge,
            destination_edge,
            max_candidates=None):
        """
        Generate a diverse set of feasible candidate routes between
        source_edge and destination_edge:
            - One direct baseline route (Source -> Destination, with
              no intermediate edges).
            - Several routes threaded through 1 to
              config.MAX_INTERMEDIATE_WAYPOINTS_PER_ROUTE randomly
              chosen intermediate waypoint edges (Source ->
              Intermediate Edges -> Destination), drawn from a pool
              of nearby discovered edges.

        Each returned candidate is one feasible route; PSO treats the
        list index of each candidate as the discrete value a
        particle's position rounds to.

        Parameters:
            source_edge      : str
            destination_edge : str
            max_candidates    : int, optional override for
                                config.MAX_CANDIDATE_ROUTES

        Returns:
            list of candidate routes, where each candidate route is a
            list of edge ID strings. May be empty if no valid route
            could be found at all.
        """
        target_count = (
            max_candidates
            if max_candidates is not None
            else config.MAX_CANDIDATE_ROUTES
        )

        candidates = []

        # ---- Baseline: direct route, no intermediate edges. ----
        # NOTE: the baseline is never rejected for containing a
        # U-turn, even though waypoint-based candidates below are.
        # This is deliberate: the baseline comes directly from
        # traci.simulation.findRoute(), which reflects SUMO's own
        # understanding of the network. If IT contains a U-turn-like
        # pattern, that reflects genuine topology (e.g. a divided
        # road or dead-end edge that can only be reached by passing
        # it and reversing) - not an artifact we introduced, and
        # rejecting it could leave zero valid candidates for a
        # destination that genuinely requires this maneuver. Waypoint
        # -based candidates below are different: WE chose those
        # intermediate points, so a U-turn there is always avoidable
        # by picking a different waypoint, and is filtered out.
        baseline_route = distance_utils.find_route_leg(
            source_edge,
            destination_edge
        )

        if baseline_route is not None:
            candidates.append(baseline_route)

        # ---- Intermediate-waypoint-based candidates. ----
        waypoint_pool = self._discover_nearby_edges(
            source_edge,
            config.CANDIDATE_ROUTE_POOL_SIZE
        )

        attempts = 0
        max_attempts = target_count * config.MAX_ROUTE_GENERATION_ATTEMPTS

        while len(candidates) < target_count and attempts < max_attempts:

            attempts += 1

            if len(waypoint_pool) == 0:
                break

            num_waypoints = random.randint(
                1,
                min(
                    config.MAX_INTERMEDIATE_WAYPOINTS_PER_ROUTE,
                    len(waypoint_pool)
                )
            )

            chosen_waypoints = random.sample(waypoint_pool, num_waypoints)

            full_waypoints = (
                [source_edge] + chosen_waypoints + [destination_edge]
            )

            candidate_route = distance_utils.build_multi_leg_route(
                full_waypoints
            )

            if candidate_route is None:
                continue

            if self._contains_uturn(candidate_route):
                continue

            if candidate_route not in candidates:
                candidates.append(candidate_route)

        return candidates


if __name__ == "__main__":

    print("route_generator.py loaded successfully.")
    print(
        "This module requires an active TraCI connection and a "
        "loaded sumolib network to run; import and use "
        "RouteGenerator from within the simulation."
    )
