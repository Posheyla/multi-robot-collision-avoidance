%BASELINE COMPARISON
clear;
clc;
close all;

setup_paths();

params = config();

params.collect_diagnostics = true;

assert(params.comparison_mode == "matched", ...
    'Use the matched physical configuration.');

rng(params.seed);

scenarios = [
    "crossing"
    "exchange"
    "narrow_passage"
];

methods = [
    "Nominal"
    "ORCA"
    "CBF"
];

%% 1. Results directory

timestamp = char(datetime('now', ...
    'Format','yyyyMMdd_HHmmss'));

outDir = fullfile( ...
    'results', ...
    'matched_baseline', ...
    timestamp);

if ~exist(outDir,'dir')
    mkdir(outDir);
end

rows = struct([]);

%% 2. Run experiments

for s = 1:numel(scenarios)

    scn = get_scenario(scenarios(s),params,4);

    for m = 1:numel(methods)

        method = methods(m);

        fprintf('\n=================================\n');

        fprintf('Scenario: %s\n',char(scenarios(s)));

        fprintf('Method: %s\n',char(method));

        fprintf('Robots: %d\n',size(scn.X0,1));

        fprintf('=================================\n');

        %% Simulation

        plant = make_plant("kinematic",params);

        history = run_simulation( ...
            scn,method,params,[],plant);

        metrics = compute_metrics(history);

        D = history.diagnostics;

        %% Common performance metrics

        r = struct();

        r.scenario = scenarios(s);

        r.method = method;

        r.N = size(scn.X0,1);

        r.completion_pct = ...
            100*metrics.completion_rate;

        finalError = vecnorm( ...
            history.X(:,1:2,end)-scn.goals,2,2);

        r.final_completion_pct = ...
            100*mean(finalError < params.goal_tolerance);

        r.completed = ...
            all(finalError < params.goal_tolerance);

        r.sim_time_s = metrics.sim_time;

        r.min_robot_distance_m = ...
            metrics.min_robot_distance;

        r.robot_safety_violation = ...
            metrics.min_robot_distance < params.d_safe;

        r.robot_collision = ...
            metrics.min_robot_distance < ...
            2*params.robot_radius;

        r.min_obstacle_clearance_m = ...
            metrics.min_obstacle_distance ...
            - params.robot_radius;

        r.obstacle_safety_violation = ...
            r.min_obstacle_clearance_m < ...
            params.obstacle_safety_margin;

        r.obstacle_collision = ...
            r.min_obstacle_clearance_m < 0;

        r.total_path_length_m = ...
            metrics.total_path_length;

        r.mean_goal_time_s = ...
            metrics.mean_time_to_goal;

        r.mean_compute_ms = ...
            1000*metrics.mean_compute_time;

        r.max_compute_ms = ...
            1000*metrics.max_compute_time;

        r.deadline_miss_pct = ...
            100*mean(history.compute_time > params.dt);

        r.max_wheel_speed_rad_s = ...
            max(abs(D.wheel_speeds),[],'all');

        r.max_linear_speed_m_s = ...
            max(abs(history.U(:,1,:)),[],'all');

        r.max_angular_speed_rad_s = ...
            max(abs(history.U(:,2,:)),[],'all');

        r.max_saturation_change = ...
            max(D.input_saturation_change);

        %% Initialize method-specific metrics

        r.constraints_checked = NaN;

        r.desired_violations = NaN;

        r.executable_violations = NaN;

        r.executable_violation_pct = NaN;

        r.mapping_induced_violations = NaN;

        r.mapping_induced_violation_pct = NaN;

        r.mapping_infeasible_robot_steps = NaN;

        r.mapping_infeasible_time_s = NaN;

        r.mean_mapping_error_m_s = NaN;

        r.max_mapping_error_m_s = NaN;

        r.active_constraints = NaN;

        r.fallback_events = NaN;

        %% ORCA diagnostics

        if method == "ORCA"

            r.constraints_checked = ...
                sum(D.constraints_checked,'all');

            r.desired_violations = ...
                sum(D.desired_violations,'all');

            r.executable_violations = ...
                sum(D.executable_violations,'all');

            r.mapping_induced_violations = ...
                sum(D.mapping_induced_violations,'all');

            if r.constraints_checked > 0

                r.executable_violation_pct = ...
                    100*r.executable_violations / ...
                    r.constraints_checked;

                r.mapping_induced_violation_pct = ...
                    100*r.mapping_induced_violations / ...
                    r.constraints_checked;

            end

            r.mapping_infeasible_robot_steps = ...
                sum(D.mapping_induced_infeasible,'all');

            r.mapping_infeasible_time_s = ...
                params.dt*sum( ...
                any(D.mapping_induced_infeasible,1));

            valid = ~D.at_rest;

            if any(valid,'all')

                r.mean_mapping_error_m_s = ...
                    mean(D.mapping_error(valid));

                r.max_mapping_error_m_s = ...
                    max(D.mapping_error(valid));

            end

        %% CBF diagnostics

        elseif method == "CBF"

            r.constraints_checked = ...
                sum(D.constraints_checked,'all');

            r.executable_violations = ...
                sum(D.constraint_violations,'all');

            if r.constraints_checked > 0

                r.executable_violation_pct = ...
                    100*r.executable_violations / ...
                    r.constraints_checked;

            end

            r.active_constraints = ...
                sum(D.active_constraints,'all');

            r.fallback_events = ...
                sum(D.fallback,'all');

        end

        %% Save results

        rows = [rows; r];

        fileBase = char( ...
            scenarios(s)+"_"+method);

        save(fullfile(outDir,[fileBase '.mat']), ...
            'history','metrics','r');

        T = struct2table(rows);

        writetable(T,fullfile(outDir,'summary.csv'));

        %% Print results

        fprintf('Final completion: %.1f %%\n', ...
            r.final_completion_pct);

        fprintf('Minimum robot distance: %.4f m\n', ...
            r.min_robot_distance_m);

        fprintf('Obstacle clearance: %.4f m\n', ...
            r.min_obstacle_clearance_m);

        fprintf('Robot safety violation: %d\n', ...
            r.robot_safety_violation);

        fprintf('Mean controller time: %.4f ms\n', ...
            r.mean_compute_ms);

        fprintf('Maximum wheel speed: %.4f rad/s\n', ...
            r.max_wheel_speed_rad_s);

        if method == "ORCA"

            fprintf('Mapping-induced violations: %d\n', ...
                r.mapping_induced_violations);

            fprintf('Mapping-induced violation rate: %.2f %%\n', ...
                r.mapping_induced_violation_pct);

        elseif method == "CBF"

            fprintf('CBF constraint violations: %d\n', ...
                r.executable_violations);

            fprintf('CBF active constraints: %d\n', ...
                r.active_constraints);

            fprintf('CBF fallback events: %d\n', ...
                r.fallback_events);

        end

    end

end

%% 3. Save final summary

T = struct2table(rows);

save(fullfile(outDir,'summary.mat'),'T','params');

writetable(T,fullfile(outDir,'summary.csv'));

disp(T);

fprintf('\nBASELINE COMPARISON COMPLETED\n');

fprintf('Results saved in:\n%s\n',outDir);
