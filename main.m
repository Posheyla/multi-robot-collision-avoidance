clear; clc; close all;

setup_paths();
params = config();
rng(params.seed);

method   = "Nominal";         % "CBF", "ORCA", "Nominal"
scenario = "narrow_passage";  % "crossing", "exchange", "narrow_passage"
N        = 4;                 % number of robots (exchange only)
viz      = "matlab";        % "none", "matlab", "coppelia"

scn     = get_scenario(scenario, params, N);
viewer  = make_viewer(viz, params);
history = run_simulation(scn, method, params, viewer);

% Replay the finished run in CoppeliaSim at real-time speed
replay_history(history, make_viewer("coppelia", params), 1.0);
