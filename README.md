# Comparative Evaluation of Decentralized Collision Avoidance Strategies for Multi-Robot Navigation

**ECE 555 — Computer Control of Robots | Fall 2026**  
North Carolina State University

## Overview

This project compares Optimal Reciprocal Collision Avoidance (ORCA) and Control Barrier Function (CBF)-based control for multi-robot navigation using differential-drive mobile robots. A nominal goal-seeking controller serves as the baseline. The objective is to evaluate the trade-offs between collision avoidance, task completion, navigation efficiency, and computational cost under common robot constraints and initial conditions.

The framework supports both ideal kinematic simulation in MATLAB and physics-in-the-loop simulation in CoppeliaSim.

## Control methods

| Method | Description |
| --- | --- |
| Nominal | Goal- and waypoint-tracking controller without collision avoidance. |
| ORCA | Reciprocal collision avoidance in planar velocity space, followed by conversion to feasible unicycle commands. |
| CBF | Decentralized reciprocal CBF-QP using look-ahead points, input bounds, and robot/obstacle avoidance constraints. |

Both avoidance controllers include configurable symmetry-breaking biases to help resolve symmetric encounters. Neither collision avoidance nor the use of a bias alone guarantees task completion in every configuration.

## Robot model

Each robot is represented by the state `X = [x, y, theta]` and control input `U = [v, omega]`:

$$
\dot{x}=v\cos\theta,\qquad \dot{y}=v\sin\theta,\qquad \dot{\theta}=\omega.
$$

The differential-drive wheel commands are obtained from

$$
\omega_R=\frac{v+L\omega/2}{r_w},\qquad
\omega_L=\frac{v-L\omega/2}{r_w},
$$

where $L$ is the wheel base and $r_w$ is the wheel radius.

Default parameters in `config.m`:

| Parameter | Value |
| --- | ---: |
| Simulation time step | 0.05 s |
| Maximum simulation duration | 60 s |
| Robot radius | 0.15 m |
| Wheel radius | 0.05 m |
| Wheel base | 0.25 m |
| Maximum linear velocity | 0.50 m/s |
| Maximum angular speed | 1.50 rad/s |
| Safety margin | 0.10 m |
| Minimum desired inter-robot separation | 0.40 m |
| Goal tolerance | 0.10 m |
| Neighbor range | 3.0 m |

## Navigation scenarios

| Scenario | Robots | Description |
| --- | --- | --- |
| `crossing` | 2 | Perpendicular paths intersecting at the origin. |
| `exchange` | Configurable (default 4) | Robots distributed on a circle navigate to antipodal goals. |
| `narrow_passage` | 4 | Robots exchange sides through a 1.2 m opening in a wall of circular obstacles, using intermediate waypoints. |

## Repository structure

```text
multi-robot-collision-avoidance/
├── cbf-controller/    # CBF-QP controller and related utilities
├── orca-controller/   # ORCA controller and velocity-space solver
├── robot-model/       # Kinematics and wheel/body velocity transformations
├── scenarios/         # Initial states, goals, waypoints and obstacles
├── simulation/        # Closed-loop simulation, plants and viewers
├── evaluation/        # Metrics, comparison plots and batch evaluation
├── results/           # Locally generated evaluation outputs
├── config.m           # Shared simulation and controller parameters
├── main.m             # Single-scenario simulation entry point
├── setup_paths.m      # Adds project directories to the MATLAB path
└── README.md
```

## Requirements

- MATLAB with Optimization Toolbox (`quadprog` and `optimoptions` are used by CBF).
- CoppeliaSim 4.6 or later for physical simulation or CoppeliaSim visualization.
- CoppeliaSim ZMQ Remote API MATLAB client and a working Java runtime for CoppeliaSim integration. MATLAB R2025a and later may require configuring an external JDK with `jenv`.
- The ZMQ server must be reachable at `127.0.0.1:23000`.

## Installation

Clone the repository and open its root directory in MATLAB:

```bash
git clone https://github.com/Posheyla/multi-robot-collision-avoidance.git
cd multi-robot-collision-avoidance
```

In the MATLAB Command Window:

```matlab
setup_paths();
params = config();
```

If the CoppeliaSim client is not detected automatically, set `params.coppelia.client_path` inside `config.m` to the installation's `programming/zmqRemoteApi/clients/matlab` directory.

## Running a simulation

### MATLAB kinematic simulation

Edit the configuration section of `main.m`:

```matlab
method   = "CBF";       % "Nominal", "ORCA", "CBF"
scenario = "crossing";  % "crossing", "exchange", "narrow_passage"
N        = 4;           % used only for exchange
viz      = "matlab";
plant    = "kinematic";
```

Run `main` from the MATLAB Command Window. For MATLAB-only execution, comment out the final `replay_history` block in `main.m`, which otherwise connects to CoppeliaSim after a kinematic run. Set `viz = "none"` for headless execution. Uncomment `plot_metrics(history, metrics)` to display evaluation plots.

### CoppeliaSim physics-in-the-loop

Open CoppeliaSim with an empty/default scene and leave the simulation stopped. The physics plant creates the robots, floor, obstacles and goal markers programmatically and controls simulation stepping.

Set the following in `main.m`:

```matlab
method   = "ORCA";
scenario = "narrow_passage";
N        = 4;
viz      = "matlab";
plant    = "coppelia";
```

Run `main` in MATLAB. The controller computes body commands, converts them into wheel velocities, and receives robot poses from CoppeliaSim after each simulation step. Change `method` to `"CBF"` or `"Nominal"` to repeat the experiment.

The `plant` setting determines the simulated dynamics; `viz` selects the viewer. CoppeliaSim visualization of a kinematic run is not equivalent to physics-in-the-loop simulation.

## Batch evaluation

To compare all three controllers across the three standard scenarios using the kinematic model, run:

```matlab
setup_paths();
params = config();
results = run_evaluation(params);
```

This executes nine simulations, prints a comparison table, generates scenario-specific comparison figures, and saves `results/comparison.mat` containing results, histories, metrics and parameters. CoppeliaSim is not required for this batch.

## Evaluation metrics

- Task completion and fraction of robots that reach their goals.
- Minimum inter-robot center-to-center distance and safety-threshold violations.
- Minimum distance from robot centers to obstacle boundaries.
- Mean and maximum time to goal (unreached goals retain infinite arrival times).
- Total and per-robot path length.
- Mean and maximum controller computation time.

The desired separation is $d_{safe}=2r_{robot}+0.10=0.40$ m. The original `compute_metrics.m` flags violations below this threshold minus a 1 mm numerical tolerance. Goal completion in that function is based on first arrival within the goal tolerance, rather than final occupancy. Controller timing excludes plant stepping and visualization.

## Team

- Erik Guetz
- Luisa Chavez Vasquez
- Muhammad Moiz
- Noah Robertson

Department of Electrical and Computer Engineering, North Carolina State University.

## References

1. J. van den Berg, S. J. Guy, M. C. Lin, and D. Manocha, “Reciprocal n-body collision avoidance,” *Robotics Research*, Springer Tracts in Advanced Robotics, vol. 70, pp. 3–19, 2011.
2. A. D. Ames, X. Xu, J. W. Grizzle, and P. Tabuada, “Control barrier function based quadratic programs for safety critical systems,” *IEEE Transactions on Automatic Control*, vol. 62, no. 8, pp. 3861–3876, 2017.
