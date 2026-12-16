"""
distance_utils.py

Generic, reusable network and route metric utilities shared across the
entire project (candidate route generation, PSO route optimization,
PSO rerouting, conflict management, and final results reporting).

This module intentionally contains NO project-specific policy (no PSO
mechanics, no conflict rules). It only knows how to measure things:
distances, travel times, congestion, stop counts, road priority,
junction sequences, and how to combine those measurements into the
single project-wide fitness score defined in config.py.

Keeping all of this in one place avoids duplicating the fitness
formula or route/junction analysis logic across multiple files.
"""

import math

import traci

import config


# ======================================================================
# BASIC GEOMETRY
# ======================================================================

def euclidean_distance(x1, y1, x2, y2):
    """
    Calculate Euclidean distance between two 2D points.

    Parameters:
        x1, y1 : coordinates of point 1
        x2, y2 : coordinates of point 2

    Returns:
        float
    """
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


def get_junction_coordinates(net, junction_id):
    """
    Return the (x, y) coordinate of a junction.

    Parameters:
        net         : sumolib network object
        junction_id : str

    Returns:
        tuple (x, y) or None if the junction cannot be found
    """
    try:
        node = net.getNode(junction_id)
        return node.getCoord()
    except Exception:
        return None


def get_edge_midpoint(net, edge_id):
    """
    Return the midpoint (x, y) of an edge, computed from the
    coordinates of its from-node and to-node.

    Parameters:
        net     : sumolib network object
        edge_id : str

    Returns:
        tuple (x, y) or None if the edge cannot be found
    """
    edge = safe_get_edge(net, edge_id)

    if edge is None:
        return None

    try:
        x1, y1 = edge.getFromNode().getCoord()
        x2, y2 = edge.getToNode().getCoord()

        return ((x1 + x2) / 2.0, (y1 + y2) / 2.0)

    except Exception:
        return None


# ======================================================================
# SAFE NETWORK ACCESSORS
# ======================================================================

def safe_get_edge(net, edge_id):
    """
    Return a sumolib edge object, or None if it does not exist /
    cannot be resolved (e.g. internal junction edges).

    Parameters:
        net     : sumolib network object
        edge_id : str

    Returns:
        sumolib Edge object or None
    """
    try:
        return net.getEdge(edge_id)
    except Exception:
        return None


def get_junction_incident_edges(net, junction_id):
    """
    Return all non-internal edges incident to a junction
    (both incoming and outgoing).

    Parameters:
        net         : sumolib network object
        junction_id : str

    Returns:
        list of edge ID strings
    """
    try:
        node = net.getNode(junction_id)
    except Exception:
        return []

    incident_ids = []

    try:
        for edge in node.getIncoming():
            edge_id = edge.getID()
            if not edge_id.startswith(":"):
                incident_ids.append(edge_id)
    except Exception:
        pass

    try:
        for edge in node.getOutgoing():
            edge_id = edge.getID()
            if not edge_id.startswith(":"):
                incident_ids.append(edge_id)
    except Exception:
        pass

    return incident_ids


# ======================================================================
# SHARED VEHICLE-POSITION UTILITY
# ======================================================================
#
# Used by BOTH emergency_controller.py (periodic emergency route
# re-optimization) and pso_rerouting.py (conflicting vehicle
# rerouting), so this "find a usable current edge" logic lives here
# exactly once.

def get_reroutable_edge(vehicle_id):
    """
    Return a valid, non-internal current edge for a vehicle, suitable
    for use as the start point of traci.simulation.findRoute().

    If the vehicle is currently traversing an internal junction edge
    (ID starting with ":"), the next normal edge in its existing
    route is used instead, since findRoute cannot operate on internal
    edges.

    Parameters:
        vehicle_id : str

    Returns:
        str (edge ID) or None if no valid edge could be resolved
    """
    try:
        road_id = traci.vehicle.getRoadID(vehicle_id)
    except Exception:
        return None

    if road_id is None or road_id == "":
        return None

    if not road_id.startswith(":"):
        return road_id

    try:
        route = traci.vehicle.getRoute(vehicle_id)
        route_index = traci.vehicle.getRouteIndex(vehicle_id)
    except Exception:
        return None

    for index in range(route_index + 1, len(route)):
        if not route[index].startswith(":"):
            return route[index]

    return None


# ======================================================================
# ROUTE -> JUNCTION SEQUENCE
# ======================================================================

def get_route_junctions(net, route_edges):
    """
    Extract the ordered sequence of junction IDs visited by a route
    (from the first edge's origin node through to the last edge's
    terminal node), with ALL duplicates removed globally (not just
    consecutive ones), preserving first-occurrence order.

    On real-world (OSM-derived) networks, a route can legitimately
    pass through the same physical junction ID twice - e.g. when it
    loops through a complex intersection cluster.

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        list of junction ID strings, in route order, with no
        duplicates anywhere in the sequence.
    """
    raw_sequence = []

    for edge_id in route_edges:

        edge = safe_get_edge(net, edge_id)

        if edge is None:
            continue

        try:
            from_node_id = edge.getFromNode().getID()
        except Exception:
            continue

        if len(raw_sequence) == 0 or raw_sequence[-1] != from_node_id:
            raw_sequence.append(from_node_id)

    if len(route_edges) > 0:

        last_edge = safe_get_edge(net, route_edges[-1])

        if last_edge is not None:

            try:
                to_node_id = last_edge.getToNode().getID()

                if len(raw_sequence) == 0 or raw_sequence[-1] != to_node_id:
                    raw_sequence.append(to_node_id)

            except Exception:
                pass

    seen = set()
    junction_sequence = []

    for junction_id in raw_sequence:
        if junction_id not in seen:
            seen.add(junction_id)
            junction_sequence.append(junction_id)

    return junction_sequence


def count_route_nodes(net, route_edges):
    """
    Count the number of distinct junctions ("nodes") traversed by a
    route. Used for the "Route Nodes Traversed" reporting statistic.

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        int
    """
    return len(get_route_junctions(net, route_edges))


# ======================================================================
# NORMALIZATION
# ======================================================================

def normalize(value, min_value, max_value):
    """
    Normalize a value into the [0, 1] range given a known min/max.

    If min_value == max_value, returns 0.0 to avoid division by zero
    (this happens when every candidate has an identical measurement).

    Parameters:
        value
        min_value
        max_value

    Returns:
        float in [0, 1]
    """
    if max_value == min_value:
        return 0.0

    normalized_value = (value - min_value) / (max_value - min_value)

    return max(0.0, min(1.0, normalized_value))


def normalize_list(values):
    """
    Min-max normalize an entire list of values into [0, 1].

    Parameters:
        values : list of float

    Returns:
        list of float, same length as input
    """
    if len(values) == 0:
        return []

    min_value = min(values)
    max_value = max(values)

    return [
        normalize(value, min_value, max_value)
        for value in values
    ]


# ======================================================================
# ROUTE-LEVEL METRICS
# ======================================================================

def route_distance(net, route_edges):
    """
    Total geometric length of a route.

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        float (meters)
    """
    total_distance = 0.0

    for edge_id in route_edges:
        edge = safe_get_edge(net, edge_id)

        if edge is not None:
            total_distance += edge.getLength()

    return total_distance


def route_travel_time(net, route_edges):
    """
    Estimated free-flow travel time of a route, using each edge's
    speed limit. Falls back to config.FALLBACK_EDGE_SPEED when an
    edge reports a zero or invalid speed.

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        float (seconds)
    """
    total_time = 0.0

    for edge_id in route_edges:
        edge = safe_get_edge(net, edge_id)

        if edge is None:
            continue

        try:
            speed = edge.getSpeed()

            if speed <= 0:
                speed = config.FALLBACK_EDGE_SPEED

            total_time += edge.getLength() / speed

        except Exception:
            continue

    return total_time


def route_congestion(route_edges):
    """
    Estimated real-time congestion level of a route, based on the
    live number of vehicles occupying each edge (from TraCI).

    Congestion is reported as the average vehicle count per edge
    across the route. Requires an active TraCI connection; returns
    0.0 if TraCI is unavailable (e.g. during offline unit testing).

    Parameters:
        route_edges : list of edge ID strings

    Returns:
        float (average vehicles per edge)
    """
    if len(route_edges) == 0:
        return 0.0

    total_vehicles = 0
    counted_edges = 0

    for edge_id in route_edges:
        try:
            total_vehicles += traci.edge.getLastStepVehicleNumber(edge_id)
            counted_edges += 1
        except Exception:
            continue

    if counted_edges == 0:
        return 0.0

    return total_vehicles / counted_edges


def is_edge_congested(edge_id):
    """
    Determine whether a single edge is currently congested, based on
    config.CONGESTION_THRESHOLD (live vehicle count on that edge).

    Parameters:
        edge_id : str

    Returns:
        bool, True if the edge's live vehicle count meets or exceeds
        the configured congestion threshold
    """
    try:
        vehicle_count = traci.edge.getLastStepVehicleNumber(edge_id)
    except Exception:
        return False

    return vehicle_count >= config.CONGESTION_THRESHOLD


def count_congested_edges(route_edges):
    """
    Count how many edges in a route are currently congested, per
    config.CONGESTION_THRESHOLD.

    Parameters:
        route_edges : list of edge ID strings

    Returns:
        int
    """
    return sum(1 for edge_id in route_edges if is_edge_congested(edge_id))


def route_stop_count(net, route_edges):
    """
    Estimate the number of likely stops along a route, based on how
    many intermediate junctions are traffic-light or priority
    controlled (as opposed to uncontrolled / right-of-way junctions).

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        int (estimated stop count)
    """
    stop_count = 0

    for edge_id in route_edges[:-1]:
        edge = safe_get_edge(net, edge_id)

        if edge is None:
            continue

        try:
            node = edge.getToNode()
            node_type = node.getType()

            if node_type in ("traffic_light", "priority", "priority_stop"):
                stop_count += 1

        except Exception:
            continue

    return stop_count


def route_average_priority(net, route_edges):
    """
    Average SUMO "priority" attribute across all edges in a route.
    Higher values represent higher-class roads (e.g. arterial roads,
    highways) in the imported network.

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        float (average priority, 0.0 if no edges resolved)
    """
    priorities = []

    for edge_id in route_edges:
        edge = safe_get_edge(net, edge_id)

        if edge is None:
            continue

        try:
            priorities.append(float(edge.getPriority()))
        except Exception:
            continue

    if len(priorities) == 0:
        return 0.0

    return sum(priorities) / len(priorities)


def route_priority_cost(net, route_edges):
    """
    Convert average road priority into a COST value (lower is
    better), so it can be combined with the other minimize-oriented
    fitness components.

    Higher-priority roads (arterials, highways) should reduce cost,
    so this is computed as an inverse relationship.

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings

    Returns:
        float (cost, lower means higher-priority roads were used)
    """
    average_priority = route_average_priority(net, route_edges)

    return 1.0 / (average_priority + 1.0)


# ======================================================================
# SHARED ROUTE-LEG CONSTRUCTION
# ======================================================================
#
# These two functions are used by BOTH route_generator.py (candidate
# generation) and pso_optimizer.py / pso_rerouting.py (decoding PSO
# particle positions into actual routes), so the route-leg-building
# logic itself lives here exactly once.

def find_route_leg(from_edge, to_edge):
    """
    Find a single route leg between two edges using
    traci.simulation.findRoute().

    Parameters:
        from_edge : str
        to_edge   : str

    Returns:
        list of edge ID strings, or None if no route was found
    """
    if from_edge == to_edge:
        return [from_edge]

    try:
        route_result = traci.simulation.findRoute(from_edge, to_edge)
        edges = list(route_result.edges)

        if len(edges) == 0:
            return None

        return edges

    except Exception:
        return None


def build_multi_leg_route(waypoint_edges):
    """
    Build one continuous route through a sequence of waypoint edges
    by concatenating individually-found legs, avoiding a duplicated
    edge where one leg ends exactly where the next leg begins.

    Parameters:
        waypoint_edges : list of edge ID strings
                         (e.g. source, via-point(s), destination)

    Returns:
        list of edge ID strings (full route), or None if any leg
        could not be found
    """
    if len(waypoint_edges) < 2:
        return None

    full_route = []

    for index in range(len(waypoint_edges) - 1):

        leg = find_route_leg(
            waypoint_edges[index],
            waypoint_edges[index + 1]
        )

        if leg is None:
            return None

        if len(full_route) > 0 and full_route[-1] == leg[0]:
            full_route.extend(leg[1:])
        else:
            full_route.extend(leg)

    return full_route


# ======================================================================
# SHARED FITNESS FORMULA
# ======================================================================

def calculate_route_fitness(net, route_edges, weights=None):
    """
    Compute the single project-wide fitness score for a candidate
    route. This is the ONLY place the fitness formula is defined; it
    is shared by both emergency route optimization (pso_optimizer.py)
    and conflicting-vehicle rerouting (pso_rerouting.py) to avoid
    duplicated logic.

    Fitness = w_time       * normalized(TravelTime)
            + w_distance   * normalized(Distance)
            + w_congestion * normalized(Congestion)
            + w_stops      * normalized(Stops)
            + w_priority   * normalized(RoadPriorityCost)

    Lower fitness is better. All five raw measurements are scaled
    into comparable ranges before weighting is applied:
        - travel_time, distance, congestion, stops are divided by a
          reasonable per-route reference value derived from route
          length, so longer/shorter routes remain comparable.
        - road priority cost is already bounded in (0, 1].

    Parameters:
        net         : sumolib network object
        route_edges : list of edge ID strings (candidate route)
        weights     : dict with keys "travel_time", "distance",
                      "congestion", "stops", "road_priority".
                      Defaults to config.FITNESS_WEIGHTS.

    Returns:
        float (fitness score, lower is better)
    """
    if weights is None:
        weights = config.FITNESS_WEIGHTS

    if len(route_edges) == 0:
        return float("inf")

    raw_travel_time = route_travel_time(net, route_edges)
    raw_distance = route_distance(net, route_edges)
    raw_congestion = route_congestion(route_edges)
    raw_stops = route_stop_count(net, route_edges)
    raw_priority_cost = route_priority_cost(net, route_edges)

    num_edges = max(1, len(route_edges))

    scaled_travel_time = raw_travel_time / num_edges
    scaled_distance = raw_distance / num_edges
    scaled_congestion = raw_congestion
    scaled_stops = raw_stops / num_edges

    fitness = (
        weights["travel_time"] * scaled_travel_time
        + weights["distance"] * scaled_distance
        + weights["congestion"] * scaled_congestion
        + weights["stops"] * scaled_stops
        + weights["road_priority"] * raw_priority_cost
    )

    return fitness


if __name__ == "__main__":

    print("distance_utils.py loaded successfully.")
    print("euclidean_distance(0, 0, 3, 4) =", euclidean_distance(0, 0, 3, 4))
    print("normalize(5, 0, 10) =", normalize(5, 0, 10))
