function metrics = compute_metrics(history)
% COMPUTE_METRICS  Performance metrics for one simulation run.
%
%   metrics = compute_metrics(history)
%
%   Proposal metrics (Section V):
%     - task completion / completion rate
%     - minimum inter-robot distance
%     - time to reach each goal
%     - path length
%     - computational time
%
%   Input history fields (from run_simulation):
%       X (N x 3 x T), U, t, compute_time, scenario, method, params

    X = history.X;
    t = history.t(:);
    params = history.params;
    goals = history.scenario.goals;
    tol = params.goal_tolerance;

    [N, ~, T] = size(X);
    pos = X(:, 1:2, :);

    % --- Goal arrival ---
    time_to_goal = inf(N, 1);
    for i = 1:N
        for k = 1:T
            if norm(pos(i, :, k) - goals(i, :)) < tol
                time_to_goal(i) = t(k);
                break;
            end
        end
    end
    arrived = isfinite(time_to_goal);
    completed = all(arrived);
    completion_rate = mean(arrived);

    % --- Path length ---
    path_length = zeros(N, 1);
    for i = 1:N
        dxy = diff(squeeze(pos(i, :, :)).', 1, 1);  % (T-1) x 2
        path_length(i) = sum(sqrt(sum(dxy.^2, 2)));
    end

    % --- Inter-robot distances over time ---
    min_robot_distance = inf;
    min_dist_trace = inf(T, 1);
    for k = 1:T
        dmin = inf;
        for i = 1:N
            for j = i+1:N
                d = norm(pos(i, :, k) - pos(j, :, k));
                if d < dmin, dmin = d; end
            end
        end
        if N < 2, dmin = inf; end
        min_dist_trace(k) = dmin;
        if dmin < min_robot_distance
            min_robot_distance = dmin;
        end
    end
    safety_violation = isfinite(min_robot_distance) && ...
                       (min_robot_distance < params.d_safe - 1e-3);


    % --- Obstacle clearance ---
    obstacles = [];
    if isfield(history.scenario, 'obstacles')
        obstacles = history.scenario.obstacles;
    end
    min_obstacle_distance = inf;
    if ~isempty(obstacles)
        for k = 1:T
            for i = 1:N
                for m = 1:size(obstacles, 1)
                    d = norm(pos(i, :, k) - obstacles(m, 1:2)) - obstacles(m, 3);
                    if d < min_obstacle_distance
                        min_obstacle_distance = d;
                    end
                end
            end
        end
    end

    % --- Compute time ---
    ct = history.compute_time(:);
    ct = ct(isfinite(ct));
    if isempty(ct)
        mean_compute_time = NaN;
        max_compute_time = NaN;
    else
        mean_compute_time = mean(ct);
        max_compute_time = max(ct);
    end

    metrics.method = string(history.method);
    metrics.scenario = string(history.scenario.name);
    metrics.N = N;
    metrics.completed = completed;
    metrics.completion_rate = completion_rate;
    metrics.time_to_goal = time_to_goal;
    metrics.mean_time_to_goal = mean(time_to_goal(arrived), 'omitnan');
    metrics.max_time_to_goal = max(time_to_goal);
    metrics.path_length = path_length;
    metrics.total_path_length = sum(path_length);
    metrics.min_robot_distance = min_robot_distance;
    metrics.min_dist_trace = min_dist_trace;
    metrics.safety_violation = safety_violation;
    metrics.d_safe = params.d_safe;
    metrics.min_obstacle_distance = min_obstacle_distance;
    metrics.mean_compute_time = mean_compute_time;
    metrics.max_compute_time = max_compute_time;
    metrics.sim_time = t(end);
end
