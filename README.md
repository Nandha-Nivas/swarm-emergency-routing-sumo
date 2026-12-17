# Swarm Based Routing Vehicle in SUMO for Emergency Services

An intelligent emergency vehicle routing system developed using **Particle Swarm Optimization (PSO)** and **Eclipse SUMO**. The project operates on a real OpenStreetMap-derived road network containing **7,349 edges and 1,634 junctions**.

The system optimizes emergency vehicle routes by evaluating multiple candidate paths based on traffic conditions. It also detects traffic conflicts, reroutes conflicting vehicles, and periodically re-optimizes the emergency vehicle's route during simulation.

## Features

- **PSO-Based Route Optimization:** Uses Particle Swarm Optimization to select the fittest route from a set of generated candidate routes.
- **Multi-Factor Fitness Evaluation:** Evaluates routes based on travel time, distance, congestion, number of stops, and road priority.
- **Traffic Conflict Detection:** Identifies vehicles that conflict with the emergency vehicle's current route.
- **PSO-Based Vehicle Rerouting:** Generates alternative routes and uses PSO to optimize the routes of conflicting vehicles.
- **Dynamic Route Re-Optimization:** Periodically evaluates the emergency vehicle's remaining route and applies a new route when it offers a travel-time improvement.
- **Real-Time SUMO Simulation:** Visualizes the emergency vehicle and surrounding traffic using the SUMO graphical interface.
- **Simulation Statistics:** Reports optimization performance, travel information, congestion, and vehicle rerouting statistics.

## Optimization Approach

The project uses Particle Swarm Optimization as its route-selection and optimization algorithm.

Candidate routes are generated using the SUMO road network. PSO evaluates these candidates and selects the route with the lowest fitness value.

The fitness function considers the following weighted factors:

- Travel Time: 40%
- Distance: 25%
- Congestion: 20%
- Number of Stops: 10%
- Road Priority: 5%

The system also applies PSO-based optimization when rerouting vehicles that conflict with the emergency vehicle.

## Technologies Used

- Python
- Eclipse SUMO 1.23.1
- TraCI (Traffic Control Interface)
- SUMO Network and OpenStreetMap
- Particle Swarm Optimization (PSO)

## Project Structure

```text
swarm-emergency-routing-sumo/
│
├── Practice_Output.net.xml
├── traffic.sumocfg
├── poisson_lambda2.rou.xml
│
├── config.py
├── conflict_manager.py
├── distance_utils.py
├── emergency_controller.py
├── main.py
├── pso_core.py
├── pso_optimizer.py
├── pso_rerouting.py
├── route_generator.py
├── simulation_manager.py
│
├── README.md
├── requirements.txt
└── .gitignore
```

## Requirements

- Python 3.x
- Eclipse SUMO 1.23.1
- SUMO_HOME environment variable configured
- SUMO binaries accessible through the system PATH

**Python Dependencies:**

The project uses `traci` and `sumolib`, which are provided by the SUMO installation. No additional pip packages are required.

## Installation and Setup

1. Install Eclipse SUMO from the official website:

   https://sumo.dlr.de/docs/Installing/index.html

2. Configure the `SUMO_HOME` environment variable to point to your SUMO installation directory.

3. Ensure that the SUMO `tools` directory is available inside `SUMO_HOME` and that the SUMO `bin` directory is accessible through your system PATH.

4. Download or clone this repository.

5. Open a terminal in the project directory.

## Running the Project

Run the following command from the project root directory:

```bash
python main.py
```

The program prompts for two inputs:

```text
Enter Source Edge:
Enter Destination Edge:
```

Provide valid source and destination edge IDs from the road network.

The system then:

1. Generates candidate routes.
2. Applies PSO to select the optimized emergency vehicle route.
3. Starts the SUMO traffic simulation.
4. Detects conflicting vehicles.
5. Performs PSO-based rerouting when necessary.
6. Periodically re-optimizes the emergency vehicle's remaining route.
7. Displays the simulation results and closes SUMO automatically.

## Dataset and Road Network

The project uses a real OpenStreetMap-derived SUMO road network.

**Network Details:**

- Total Road Edges: 7,349
- Total Junctions: 1,634

The network file, SUMO configuration file, and traffic route file are included in this repository.

## Simulation Results

The simulation provides information about:

- Selected emergency vehicle route
- PSO optimization results
- Best fitness value
- Route optimization execution time
- Detected traffic conflicts
- Number of vehicles successfully rerouted
- Average congestion index
- Emergency vehicle travel distance and time
- Number of emergency route re-optimizations

The SUMO graphical interface provides a visual representation of the emergency vehicle movement and surrounding traffic.

## Author

**Nandha Nivas**

GitHub: https://github.com/Nandha-Nivas

## Repository

https://github.com/Nandha-Nivas/swarm-emergency-routing-sumo
