clear; clc; close all;

setup_paths();
params = config();
rng(params.seed);

method   = "ORCA";         % "CBF", "ORCA", "Nominal"
scenario = "narrow_passage";  % "crossing", "exchange", "narrow_passage"
N        = 4;                 % number of robots (exchange only)
viz      = "matlab";        % "none", "matlab", "coppelia"
plant    = "coppelia";     % "kinematic" (ideal model), "coppelia" (physics in the loop)


scn     = get_scenario(scenario, params, N);
viewer  = make_viewer(viz, params);
history = run_simulation(scn, method, params, viewer, make_plant(plant, params));

% Metrics for this run
metrics = compute_metrics(history);
print_metrics(metrics);
% plot_metrics(history, metrics);

% Full Nominal / ORCA / CBF comparison across all scenarios:
% results = run_evaluation(params);

% Replay the finished run in CoppeliaSim at real-time speed

% (a physics run was already shown live in CoppeliaSim)
if plant == "kinematic"
    replay_history(history, make_viewer("coppelia", params), 1.0);
end

