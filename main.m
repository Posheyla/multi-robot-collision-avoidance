clear; clc; close all;

setup_paths();
params = config();
rng(params.seed);

method   = "ORCA";            % "CBF", "ORCA", "Nominal"
scenario = "crossing";        % "crossing", "exchange", "narrow_passage"
N        = 4;                 % number of robots (exchange only)
viz      = "matlab";          % "none", "matlab", "coppelia"

scn     = get_scenario(scenario, params, N);
viewer  = make_viewer(viz, params);
history = run_simulation(scn, method, params, viewer);

% Metrics for this run
metrics = compute_metrics(history);
print_metrics(metrics);
% plot_metrics(history, metrics);

% Full Nominal / ORCA / CBF comparison across all scenarios:
% results = run_evaluation(params);

% Replay the finished run in CoppeliaSim at real-time speed
% replay_history(history, make_viewer("coppelia", params), 1.0);
