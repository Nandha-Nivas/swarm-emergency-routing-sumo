"""
main.py

Entry point for the SUMO Emergency Vehicle Routing project
(Pure PSO edition).

Responsibilities:
    1. Verify the SUMO_HOME environment variable is configured and
       make its `tools` directory importable (needed for `traci` and
       `sumolib`, which every other project module depends on).
    2. Prompt the user for exactly two inputs:
           Enter Source Edge:
           Enter Destination Edge:
    3. Hand off to SimulationManager, which runs the entire pipeline:
       Candidate Route Generation -> PSO Route Optimization ->
       Conflict Detection -> PSO Rerouting -> Simulation Results ->
       automatic SUMO shutdown.

There is NO Dijkstra, NO A*, NO P-Median, and NO Genetic Algorithm
anywhere in this project. PSO is the only optimization algorithm used.
"""

import os
import sys


def check_sumo_home():
    """
    Verify that the SUMO_HOME environment variable is set, and add
    its `tools` subdirectory to sys.path so that `import traci` and
    `import sumolib` succeed in every other project module (on
    systems where SUMO_HOME/tools is not already permanently present
    on PYTHONPATH).

    Returns:
        bool, True if SUMO_HOME was found and configured successfully
    """
    if "SUMO_HOME" not in os.environ:
        print(
            "ERROR: Environment variable 'SUMO_HOME' is not set.\n"
            "Please set it to your SUMO installation directory "
            "before running this program.\n"
            "Example (Windows):   setx SUMO_HOME \"C:\\Program Files "
            "(x86)\\Eclipse\\Sumo\"\n"
            "Example (Linux/Mac): export SUMO_HOME=/usr/share/sumo"
        )
        return False

    tools_path = os.path.join(os.environ["SUMO_HOME"], "tools")

    if not os.path.isdir(tools_path):
        print(
            f"ERROR: SUMO_HOME is set to '{os.environ['SUMO_HOME']}' "
            f"but no 'tools' directory was found inside it."
        )
        return False

    if tools_path not in sys.path:
        sys.path.append(tools_path)

    return True


def get_user_input():
    """
    Prompt the user for exactly the two required inputs: the source
    edge ID and the destination edge ID.

    Returns:
        tuple (source_edge, destination_edge)
        Returns (None, None) if either input was left empty.
    """
    source_edge = input("Enter Source Edge: ").strip()
    destination_edge = input("Enter Destination Edge: ").strip()

    if len(source_edge) == 0 or len(destination_edge) == 0:
        print("ERROR: Source and destination edges cannot be empty.")
        return None, None

    return source_edge, destination_edge


def main():
    """
    Program entry point.
    """
    if not check_sumo_home():
        sys.exit(1)

    # SimulationManager (and every module it imports) uses `traci`
    # and `sumolib` at module level, so it must only be imported
    # after SUMO_HOME/tools has been added to sys.path above.
    from simulation_manager import SimulationManager

    source_edge, destination_edge = get_user_input()

    if source_edge is None or destination_edge is None:
        sys.exit(1)

    manager = SimulationManager()
    manager.run(source_edge, destination_edge)


if __name__ == "__main__":
    main()
