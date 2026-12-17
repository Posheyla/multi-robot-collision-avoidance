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
| ORCA | Reciprocal collision avoidance in planar velocity space, followed by conversion to bounded unicycle commands; this mapping may violate the original velocity-space constraints. |
| CBF | Decentralized reciprocal CBF-QP using look-ahead points, input bounds, and robot/obstacle avoidance constraints. |

Both avoidance controllers include configurable symmetry-breaking biases to help resolve symmetric encounters. Neither collision avoidance nor the use of a bias alone guarantees task completion in every configuration.

## Simulation Demonstrations

The following simulations illustrate decentralized
multi-robot collision avoidance using ORCA and
Control Barrier Function (CBF)-based controllers
in CoppeliaSim.

### Multi-Robot Exchange

Robots navigate toward antipodal goals while
avoiding collisions with neighboring robots.

| ORCA | CBF |
| :---: | :---: |
| <img src="media/exchange_orca.gif" width="400"> | <img src="media/exchange_cbf.gif" width="400"> |

### Narrow Passage

Robots navigate through a constrained environment
while avoiding neighboring robots and static obstacles.

| ORCA | CBF |
| :---: | :---: |
| <img src="media/narrow_passage_orca.gif" width="400"> | <img src="media/narrow_passage_cbf.gif" width="400"> |

These demonstrations illustrate the navigation behavior
of both controllers under different environmental
constraints and multi-robot interactions.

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
├── results/           # Local outputs and tracked final summaries
│   └── final/         # Consolidated CSV files and PNG figures
├── config.m           # Shared simulation and controller parameters
├── main.m             # Single-scenario simulation entry point
├── setup_paths.m      # Adds project directories to the MATLAB path
├── run_baseline_comparison.m
├── analyze_baseline.m
├── run_parameter_sensitivity.m
├── run_scalability_deadlocks.m
├── run_physics_validation.m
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

## Final experimental configuration

The final campaign uses the matched configuration in `config.m`. Both controllers share robot geometry, initial conditions, goals, velocity bounds, sampling period, and physical safety requirements. The static-obstacle surface clearance requirement is 0.10 m for both methods, and the minimum center-to-center separation is 0.40 m.

Compared with the preliminary implementation, ORCA's static-obstacle margin was increased from 0.02 m to 0.10 m, and its additional 0.01 m inter-robot buffer was removed. The original velocity-space formulation and differential-drive mapping were retained. Controller diagnostics were added to monitor ORCA constraints before and after mapping, CBF constraint activity and violations, and commanded wheel speeds.

| Controller-specific parameter | Default |
| --- | ---: |
| ORCA time horizon | 3 s |
| ORCA right bias | 0.15 m/s |
| CBF barrier gain | 2 1/s |
| CBF look-ahead distance | 0.05 m |
| CBF angular bias | 2 rad/s |

The CBF uses a look-ahead point displaced by 0.05 m from the robot center. Its internal pairwise separation threshold is therefore 0.50 m, compensating for the two displaced points to enforce the common 0.40 m physical requirement geometrically. This sufficient condition can introduce conservatism. The algorithm-specific parameters and symmetry-breaking mechanisms are not identical and are not directly interchangeable.

## Reproducing the final experiments

Run the following from the repository root in MATLAB, using the matched configuration. The first four commands use the kinematic model; run the baseline before its offline analysis and the sensitivity study before the scalability/deadlock analysis.

```matlab
setup_paths();
run_baseline_comparison();
analyze_baseline();
run_parameter_sensitivity();
run_scalability_deadlocks();
```

For the physics-based experiments, open CoppeliaSim with an empty/default scene and leave the simulation stopped before running:

```matlab
run_physics_validation();
```

The scripts generate timestamped local result folders. `analyze_baseline` reads saved baseline histories (by default, the latest baseline folder); the scalability script can also analyze saved sensitivity histories. These histories must be generated locally because individual MAT files are not included in the consolidated results. The original `run_evaluation` remains available for the basic comparison.

Validation tests are available in `evaluation/test_shared_configuration.m` and `evaluation/test_kinematic_feasibility.m`.

| Experiment | Scope | Runs |
| --- | --- | ---: |
| Baseline | Three controllers, three scenarios | 9 |
| Parameter sensitivity | Five ORCA horizons and five CBF gains, three scenarios | 30 |
| Scalability | Exchange with 2, 4, 8, 16 and 32 robots | 10 |
| Symmetry-breaking | Bias enabled/disabled, exchange and narrow passage | 8 |
| Physics validation | Kinematic and CoppeliaSim comparisons, including narrow-passage sampling study | 22 |
| Total | Includes repeated reference runs | 79 |

## Final results

The tracked `results/final/` directory contains eight CSV summaries and eleven PNG figures. Preliminary results and individual simulation histories are excluded from this consolidated collection.

| Experiment | CSV summaries | Figures |
| --- | --- | --- |
| Baseline | [Summary](results/final/baseline/summary.csv), [Extended metrics](results/final/baseline/extended_summary.csv) | [Crossing](results/final/baseline/crossing_profiles.png), [Exchange](results/final/baseline/exchange_profiles.png), [Narrow passage](results/final/baseline/narrow_passage_profiles.png) |
| Sensitivity | [Summary](results/final/sensitivity/summary.csv) | [Crossing](results/final/sensitivity/crossing_sensitivity.png), [Exchange](results/final/sensitivity/exchange_sensitivity.png), [Narrow passage](results/final/sensitivity/narrow_passage_sensitivity.png) |
| Scalability and deadlocks | [Summary](results/final/scalability/summary.csv), [Bias](results/final/scalability/bias_summary.csv), [Sensitivity deadlocks](results/final/scalability/sensitivity_deadlock_summary.csv) | [Scalability](results/final/scalability/scalability.png), [Bias comparison](results/final/scalability/bias_comparison.png) |
| Physics validation | [Summary](results/final/physics/summary.csv), [Discretization](results/final/physics/discretization.csv) | [Crossing](results/final/physics/crossing_physics.png), [Exchange](results/final/physics/exchange_physics.png), [Narrow passage](results/final/physics/narrow_passage_physics.png) |

### Main findings

- ORCA completed the successful baseline scenarios faster and required less controller computation time, while CBF maintained larger inter-robot separations.
- ORCA velocity-space constraints can be violated after mapping to differential-drive commands. Such constraint violations do not necessarily imply physical collisions.
- In the exchange scalability study, CBF completed the eight-robot case, whereas ORCA stalled. Both methods failed to complete the 16- and 32-robot cases within the simulation horizon.
- Symmetry-breaking improved completion in the evaluated symmetric encounters, but neither controller guarantees liveness.
- Both avoidance controllers completed all three CoppeliaSim baseline scenarios. In narrow passage, ORCA reached approximately 0.3947 m minimum separation, below the 0.40 m requirement, while CBF maintained approximately 0.4907 m. The ORCA margin violation is not equivalent to geometric overlap.
- Reducing the requested sampling period from 50 ms to 25 ms did not eliminate the ORCA separation violation in the physics-based narrow-passage experiment.

![Scalability results](results/final/scalability/scalability.png)

![Narrow passage physics validation](results/final/physics/narrow_passage_physics.png)

### Extended metrics and limitations

The final analysis additionally reports final goal occupancy, robot surface-to-obstacle surface clearance, normalized control effort and total variation, commanded wheel speeds, controller constraint diagnostics, stalled robots, controller runtime percentiles and deadline misses, and pose-derived velocity tracking errors. Normalized effort is a control-input metric, not measured energy consumption. Stalled behavior is a finite-window diagnostic, not a formal proof of deadlock.

The final safety summaries use the physical separation and surface-clearance thresholds directly; small numerical violations may therefore be flagged even when the legacy metrics use a tolerance. Safety is evaluated at recorded simulation samples, not certified continuously. Controller timing is not end-to-end system latency. Commanded wheel speeds do not establish actuator feasibility without independent actuator-limit verification.

The comparison evaluates these particular implementations and parameter choices, including different symmetry-breaking heuristics and the CBF look-ahead geometry. It does not establish universal superiority or formal robustness. The experiments are simulation-based, without statistical repetitions across independent trials or validation on physical robots. The sampling-period study should be interpreted with the simulator stepping configuration in mind.

## Team

- Erik Guetz
- Luisa Chavez Vasquez
- Muhammad Moiz
- Noah Robertson

Department of Electrical and Computer Engineering, North Carolina State University.

## References

1. J. van den Berg, S. J. Guy, M. C. Lin, and D. Manocha, “Reciprocal n-body collision avoidance,” *Robotics Research*, Springer Tracts in Advanced Robotics, vol. 70, pp. 3–19, 2011.
2. A. D. Ames, X. Xu, J. W. Grizzle, and P. Tabuada, “Control barrier function based quadratic programs for safety critical systems,” *IEEE Transactions on Automatic Control*, vol. 62, no. 8, pp. 3861–3876, 2017.
