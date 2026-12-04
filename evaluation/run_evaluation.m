function results = run_evaluation(params)
% RUN_EVALUATION  Batch comparison across scenarios and methods.
%
%   results = run_evaluation()
%   results = run_evaluation(params)
%
%   Runs Nominal / ORCA / CBF on crossing, exchange (N=4), and
%   narrow_passage with viz="none". Prints a summary table, saves
%   results/comparison.mat, and opens comparison plots.
%
%   Note: CBF is still a passthrough until that module is implemented,
%   so its metrics will match Nominal.

    if nargin < 1 || isempty(params)
        params = config();
    end

    setup_paths();
    rng(params.seed);

    scenarios = {"crossing", "exchange", "narrow_passage"};
    methods   = {"Nominal", "ORCA", "CBF"};
    N_exchange = 4;

    results = struct([]);
    histories = {};
    metrics_list = {};
    row = 0;

    fprintf('\nRunning evaluation batch...\n');

    for s = 1:numel(scenarios)
        scn_name = scenarios{s};
        if scn_name == "exchange"
            N = N_exchange;
        else
            N = [];  % scenario decides
        end

        if isempty(N)
            scn = get_scenario(scn_name, params);
        else
            scn = get_scenario(scn_name, params, N);
        end

        for m = 1:numel(methods)
            method = methods{m};
            fprintf('  %s / %s ... ', method, scn_name);

            history = run_simulation(scn, method, params, []);
            metrics = compute_metrics(history);
            print_metrics(metrics);

            row = row + 1;
            results(row).method = metrics.method;
            results(row).scenario = metrics.scenario;
            results(row).N = metrics.N;
            results(row).completed = metrics.completed;
            results(row).completion_rate = metrics.completion_rate;
            results(row).min_robot_distance = metrics.min_robot_distance;
            results(row).safety_violation = metrics.safety_violation;
            results(row).min_obstacle_distance = metrics.min_obstacle_distance;
            results(row).mean_time_to_goal = metrics.mean_time_to_goal;
            results(row).max_time_to_goal = metrics.max_time_to_goal;
            results(row).total_path_length = metrics.total_path_length;
            results(row).mean_compute_time = metrics.mean_compute_time;
            results(row).max_compute_time = metrics.max_compute_time;
            results(row).sim_time = metrics.sim_time;

            histories{row} = history; %#ok<AGROW>
            metrics_list{row} = metrics; %#ok<AGROW>
        end
    end

    print_table(results);

    % Save under results/ (gitignored)
    root = fileparts(fileparts(mfilename('fullpath')));
    out_dir = fullfile(root, 'results');
    if ~exist(out_dir, 'dir'), mkdir(out_dir); end
    out_mat = fullfile(out_dir, 'comparison.mat');
    save(out_mat, 'results', 'histories', 'metrics_list', 'params');
    fprintf('Saved %s\n', out_mat);

    % One figure set per scenario (Nominal vs ORCA vs CBF)
    for s = 1:numel(scenarios)
        idx = find(strcmp(string({results.scenario}), scenarios{s}));
        plot_metrics(histories(idx), metrics_list(idx));
    end
end

function print_table(results)
    fprintf('\n==================== Comparison table ====================\n');
    fprintf('%-8s %-15s %3s %5s %8s %8s %8s %10s\n', ...
            'Method', 'Scenario', 'N', 'Done', 'd_min', 'T_goal', 'Path', 't_cpu_ms');
    fprintf('%s\n', repmat('-', 1, 72));
    for r = 1:numel(results)
        res = results(r);
        t_goal = res.max_time_to_goal;
        if ~isfinite(t_goal), t_goal_str = 'Inf'; else, t_goal_str = sprintf('%.2f', t_goal); end
        fprintf('%-8s %-15s %3d %5s %8.3f %8s %8.2f %10.3f\n', ...
                res.method, res.scenario, res.N, string(res.completed), ...
                res.min_robot_distance, t_goal_str, res.total_path_length, ...
                1e3 * res.mean_compute_time);
    end
    fprintf('%s\n', repmat('=', 1, 72));
end
