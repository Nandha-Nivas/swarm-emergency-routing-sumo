"""
config.py

Central configuration module for the SUMO Emergency Vehicle Routing
project (Pure PSO edition).

Every tunable constant used anywhere in the project MUST live here.
No other module should hardcode a magic number, weight, path, or ID.

This is a PURE Particle Swarm Optimization implementation. There is
NO Dijkstra algorithm, NO A*, NO P-Median / Corridor Facility
Selection, and NO Genetic Algorithm anywhere in this project. Every
routing decision is made by generating a feasible search space of
candidate routes (route_generator.py) and optimizing over that space
exclusively with PSO (pso_core.py / pso_optimizer.py / pso_rerouting.py).

Sections:
    1. Path Configuration
    2. SUMO Simulation Configuration
    3. Emergency Vehicle Configuration
    4. PSO (Particle Swarm Optimization) Configuration
    5. Fitness Function Weights
    6. Candidate Route Generation Configuration
    7. Conflict Detection Configuration
    8. Reporting Configuration
"""

import os


# ======================================================================
# 1. PATH CONFIGURATION
# ======================================================================

# BASE_DIR resolves to the directory containing this config.py file
# (i.e. the folder holding all the project's Python scripts).
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------
# EVALUATOR / FACULTY OVERRIDE
# ----------------------------------------------------------------
# If you are running this project on a different machine and the
# automatic detection below does not find your files, set the exact
# folder that contains traffic.sumocfg and Practice_Output.net.xml
# here (leave it as None to keep automatic detection).
#
# Example (Windows):
#   MANUAL_DATA_DIR = r"C:\Users\YourName\Desktop\SUMO Project"
# Example (Linux/Mac):
#   MANUAL_DATA_DIR = "/home/yourname/sumo_project"
MANUAL_DATA_DIR = None

# DATA_DIR is where the SUMO data files (net file, .sumocfg, route
# files) actually live. By default this is auto-detected as one
# directory above BASE_DIR (matching this project's folder layout:
# the .py scripts sit in their own subfolder, one level below the
# folder containing the SUMO data files). Set MANUAL_DATA_DIR above
# to override this on a different machine/folder layout.
DATA_DIR = MANUAL_DATA_DIR if MANUAL_DATA_DIR is not None else os.path.dirname(BASE_DIR)

# SUMO configuration file (relative to DATA_DIR).
# Update the filename here if your .sumocfg is named differently.
SUMO_CFG_FILE = os.path.join(DATA_DIR, "traffic.sumocfg")

# SUMO network file (relative to DATA_DIR).
# Must match the <net-file> value declared inside SUMO_CFG_FILE.
NET_FILE = os.path.join(DATA_DIR, "Practice_Output.net.xml")


# ======================================================================
# 2. SUMO SIMULATION CONFIGURATION
# ======================================================================

# Whether to launch SUMO with the graphical interface (sumo-gui) or
# the headless binary (sumo).
USE_SUMO_GUI = True

# Hard safety cap on simulation steps. The simulation will also stop
# automatically as soon as the emergency vehicle reaches its
# destination, whichever happens first.
MAX_SIMULATION_STEPS = 5000

# Length of a single simulation step in seconds. Must match the
# <step-length> value declared inside SUMO_CFG_FILE.
STEP_LENGTH = 1.0

# Name of the SUMO GUI view used for automatically tracking the
# emergency vehicle (only relevant when USE_SUMO_GUI is True).
GUI_VIEW_NAME = "View #0"

# How many simulation steps to wait after adding the emergency
# vehicle before it is guaranteed to appear in traci.vehicle.getIDList().
VEHICLE_INSERTION_WAIT_STEPS = 5


# ======================================================================
# 3. EMERGENCY VEHICLE CONFIGURATION
# ======================================================================

# Fixed ID for the dedicated emergency vehicle created by the program.
EMERGENCY_VEHICLE_ID = "emergency_0"

# Vehicle type ID used as the base type when adding the emergency
# vehicle. This must exist in SUMO's default type set; the controller
# customizes its class/color/speed on top of this base type.
EMERGENCY_VEHICLE_BASE_TYPE = "DEFAULT_VEHTYPE"

# SUMO vehicle class assigned to the emergency vehicle. This grants
# right-of-way behavior consistent with real emergency vehicles.
EMERGENCY_VEHICLE_CLASS = "emergency"

# RGB(A) color used to visually highlight the emergency vehicle
# inside the SUMO GUI.
EMERGENCY_VEHICLE_COLOR = (255, 0, 0, 255)

# Speed factor multiplier applied to the emergency vehicle
# (1.0 = normal speed, > 1.0 = faster than normal traffic).
EMERGENCY_VEHICLE_SPEED_FACTOR = 1.3

# Departure time (in simulation seconds) used when inserting the
# emergency vehicle via traci.vehicle.add().
EMERGENCY_VEHICLE_DEPART_TIME = "0"

# How often (in simulation steps) the emergency vehicle's route is
# re-optimized from its CURRENT position onward, using PSO again.
# This lets the emergency route adapt to changing live traffic
# conditions during transit, rather than being optimized only once
# at the very start. Each re-optimization event (including the
# initial one at insertion) increments the "Emergency Route
# Re-Optimizations" statistic.
EMERGENCY_ROUTE_REOPTIMIZATION_INTERVAL = 10


# ======================================================================
# 4. PSO (PARTICLE SWARM OPTIMIZATION) CONFIGURATION
# ======================================================================
#
# PSO is the ONLY optimization algorithm used anywhere in this
# project - both for the emergency vehicle's own route and for
# rerouting conflicting vehicles. These parameters control every PSO
# run performed by pso_core.py.

# Number of particles per PSO run. Each particle represents one
# feasible candidate route (via a continuous position that rounds to
# a discrete index into the current candidate-route list).
PSO_PARTICLE_COUNT = 50

# Maximum number of PSO iterations performed before returning the
# best solution found so far (the PSO termination condition).
PSO_MAX_ITERATIONS = 100

# Inertia weight (w). Controls how much of a particle's previous
# velocity is retained.
PSO_INERTIA_WEIGHT = 0.70

# Cognitive coefficient (c1). Controls attraction towards the
# particle's own personal best position.
PSO_COGNITIVE_COEFFICIENT = 2.00

# Social coefficient (c2). Controls attraction towards the swarm's
# global best position.
PSO_SOCIAL_COEFFICIENT = 2.00

# Minimum and maximum velocity clamp applied at every iteration to
# keep particle positions from oscillating out of the valid index
# range of candidate routes.
PSO_VELOCITY_MIN = -4.0
PSO_VELOCITY_MAX = 4.0

# Human-readable label for the optimization algorithm, used in the
# final results report.
OPTIMIZATION_ALGORITHM_NAME = "Particle Swarm Optimization"


# ======================================================================
# 5. FITNESS FUNCTION WEIGHTS
# ======================================================================

# Fitness = 0.40 * TravelTime + 0.25 * Distance + 0.20 * Congestion
#         + 0.10 * Stops       + 0.05 * RoadPriority
#
# Lower fitness is better. All five components are normalized to a
# comparable scale before these weights are applied (see
# distance_utils.py for the exact computation).
FITNESS_WEIGHTS = {
    "travel_time": 0.40,
    "distance": 0.25,
    "congestion": 0.20,
    "stops": 0.10,
    "road_priority": 0.05,
}


# ======================================================================
# 6. CANDIDATE ROUTE GENERATION CONFIGURATION
# ======================================================================
#
# There is no Corridor Facility Selection / P-Median stage in this
# project. Candidate routes are generated directly from the SUMO
# network by route_generator.py: one direct baseline route, plus
# several routes threaded through randomly discovered intermediate
# waypoint edges near the source/current position.

# Maximum number of candidate routes generated for PSO to evaluate,
# per optimization call (both for the emergency vehicle and for a
# conflicting vehicle being rerouted).
MAX_CANDIDATE_ROUTES = 15

# Maximum number of intermediate waypoint edges combined into a
# single candidate route (in addition to the direct baseline route,
# which has zero intermediate waypoints).
MAX_INTERMEDIATE_WAYPOINTS_PER_ROUTE = 3

# Size of the pool of randomly discovered nearby edges from which
# intermediate waypoints are drawn when building diverse candidates.
CANDIDATE_ROUTE_POOL_SIZE = 12

# Maximum number of randomized generation attempts made while trying
# to reach MAX_CANDIDATE_ROUTES valid, distinct candidates, before
# giving up early.
MAX_ROUTE_GENERATION_ATTEMPTS = 5

# Assumed average speed (m/s) used as a fallback when an edge
# reports a zero or invalid speed value while estimating travel time.
FALLBACK_EDGE_SPEED = 5.0


# ======================================================================
# 7. CONFLICT DETECTION CONFIGURATION
# ======================================================================

# Minimum number of shared edges between a vehicle's current route
# and the emergency vehicle's route for that vehicle to be flagged
# as "conflicting".
CONFLICT_MIN_SHARED_EDGES = 1

# How often (in simulation steps) conflict detection is re-run.
CONFLICT_CHECK_INTERVAL = 1

# Live vehicle-count threshold (per edge) above which an edge is
# considered congested. Candidate routes are penalized for
# containing congested edges, and route_generator.py prefers
# discovering detour edges that stay below this threshold when
# alternatives are available.
CONGESTION_THRESHOLD = 5


# ======================================================================
# 8. REPORTING CONFIGURATION
# ======================================================================

# Width (in characters) of the "====" separator lines used in the
# final Simulation Results report.
REPORT_SEPARATOR_WIDTH = 60
