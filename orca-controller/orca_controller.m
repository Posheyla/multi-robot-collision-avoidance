function [U, diagnostics] = orca_controller( X, U_nom, U_prev, params)
% ORCA_CONTROLLER  Reciprocal collision avoidance for unicycle robots.
%
%   U = orca_controller(X, U_nom, U_prev, params)
%
%   Classic 2D ORCA (van den Berg / RVO2) in holonomic velocity space,
%   then mapped to feasible [v, omega] via velocity_to_unicycle.
%
%   Preferred velocity is goal-directed, recovered from U_nom (where
%   omega = k_omega * e_theta from the nominal controller). This avoids
%   freezing when the robot is not yet facing its goal.
%
%   Inputs:
%       X      - N x 3 [x, y, theta]
%       U_nom  - N x 2 nominal [v, omega]
%       U_prev - N x 2 previous [v, omega]
%       params - shared config (d_safe, neighbor_range, orca.time_horizon, ...)
%   Output:
%       U      - N x 2 collision-avoiding [v, omega]

    N = size(X, 1);

    % At-goal robots: nominal is already zero — keep them stopped
    at_rest = (abs(U_nom(:, 1)) < 1e-9) & (abs(U_nom(:, 2)) < 1e-9);

    V_pref = preferred_velocity(X, U_nom, params);
    V_cur  = unicycle_to_velocity(X, U_prev);
    V_new  = zeros(N, 2);
    %% Optional diagnostic storage

    collectDiagnostics = nargout > 1;
    
    if collectDiagnostics
    
        allNormals = cell(N,1);
        allOffsets = cell(N,1);
    
    end

    if ~isfield(params, 'obstacles') || isempty(params.obstacles)
        obstacles = zeros(0, 3);
    else
        obstacles = params.obstacles;
    end

    for i = 1:N
        if at_rest(i)
            V_new(i, :) = [0, 0];
            continue;
        end
        neighbors = neighbor_list(i, X, V_cur, params);
        [normals, offsets] = orca_lines(X(i, 1:2), V_cur(i, :), ...
                                        neighbors, obstacles, params);
        if collectDiagnostics

            allNormals{i} = normals;
            allOffsets{i} = offsets;
        
        end
        % Symmetry-breaking bias only when the goal-directed velocity
        % conflicts with a neighbor robot (agent lines come first).
        v_pref_i = V_pref(i, :);
        n_agent = numel(neighbors);
        if n_agent > 0 && any(normals(1:n_agent, :) * v_pref_i.' < offsets(1:n_agent))
            v_pref_i = add_right_bias(v_pref_i, params);
        end

        V_new(i, :) = orca_lp_2d(v_pref_i, normals, offsets, params.v_max);
    end

    U = velocity_to_unicycle(X, V_new, params);

    % Preserve in-place turning when ORCA preferred a near-zero plane velocity
    % but nominal still wants to rotate toward the goal.
    for i = 1:N
        if at_rest(i)
            U(i, :) = [0, 0];
        elseif norm(V_new(i, :)) < 1e-6 && abs(U_nom(i, 2)) > 1e-6
            U(i, :) = [0, U_nom(i, 2)];
            U(i, :) = saturate_controls(U(i, :), params);
        end
    end


    %% Kinematic feasibility diagnostics
    
    if collectDiagnostics
    
        % Executable instantaneous Cartesian velocity
        V_exec = unicycle_to_velocity(X, U);
    
        diagnostics.V_desired = V_new;
        diagnostics.V_executable = V_exec;
    
        % Difference introduced by nonholonomic mapping
        diagnostics.mapping_error = ...
            vecnorm(V_new - V_exec, 2, 2);
    
        diagnostics.min_residual_desired = nan(N,1);
        diagnostics.min_residual_executable = nan(N,1);
    
        diagnostics.constraints_checked = zeros(N,1);
    
        diagnostics.desired_violations = zeros(N,1);
        diagnostics.executable_violations = zeros(N,1);
    
        diagnostics.mapping_induced_violations = zeros(N,1);
    
        diagnostics.mapping_induced_infeasible = false(N,1);
    
        tol = 1e-7;
    
        for i = 1:N
    
            normals = allNormals{i};
            offsets = allOffsets{i};
    
            if isempty(normals)
                continue;
            end
    
            % ORCA half-plane residuals:
            % n' * velocity - offset >= 0
    
            residualDesired = ...
                normals * V_new(i,:)' - offsets;
    
            residualExecutable = ...
                normals * V_exec(i,:)' - offsets;
    
            diagnostics.constraints_checked(i) = ...
                numel(offsets);
    
            diagnostics.min_residual_desired(i) = ...
                min(residualDesired);
    
            diagnostics.min_residual_executable(i) = ...
                min(residualExecutable);
    
            diagnostics.desired_violations(i) = ...
                sum(residualDesired < -tol);
    
            diagnostics.executable_violations(i) = ...
                sum(residualExecutable < -tol);
    
            diagnostics.mapping_induced_violations(i) = ...
                sum(residualDesired >= -tol & ...
                    residualExecutable < -tol);
    
            diagnostics.mapping_induced_infeasible(i) = ...
                all(residualDesired >= -tol) && ...
                any(residualExecutable < -tol);
    
        end
    
        diagnostics.wheel_speeds = ...
            body_to_wheel(U, params);
    
        diagnostics.at_rest = at_rest;
    
    end

end

function V_pref = preferred_velocity(X, U_nom, params)
% Goal-directed holonomic preferred velocity: speed min(k_v * d, v_max)
% straight toward the goal.
%
% Uses params.goals (set by run_simulation). Recovering the heading error
% from U_nom is wrong once omega saturates (|e_theta| > omega_max/k_omega),
% so U_nom is only used as a fallback when goals are not provided.

    if isfield(params, 'goals') && ~isempty(params.goals)
        dp = params.goals - X(:, 1:2);
        d  = sqrt(sum(dp.^2, 2));
        heading_goal = atan2(dp(:, 2), dp(:, 1));
        speed = min(params.k_v * d, params.v_max);
        speed(d < params.goal_tolerance) = 0;
    else
        e_theta = U_nom(:, 2) / max(params.k_omega, 1e-9);
        heading_goal = X(:, 3) + e_theta;
        c = cos(e_theta);
        speed = zeros(size(e_theta));
        facing = c > 1e-3;
        speed(facing) = U_nom(facing, 1) ./ c(facing);
        speed(~facing) = params.v_max;
        speed = min(max(speed, 0), params.v_max);
    end

    % Fully stopped nominal (at goal): preferred velocity zero
    stopped = (abs(U_nom(:, 1)) < 1e-9) & (abs(U_nom(:, 2)) < 1e-9);
    speed(stopped) = 0;

    V_pref = [speed .* cos(heading_goal), speed .* sin(heading_goal)];
end

function v = add_right_bias(v, params)
% Right-hand passing bias (perpendicular to v) to break symmetric ORCA
% deadlocks. Scaled by speed so it vanishes near the goal.

    if isfield(params, 'orca') && isfield(params.orca, 'right_bias')
        bias = params.orca.right_bias;
    else
        bias = 0.1;  % [m/s] at full preferred speed
    end
    speed = norm(v);
    if speed < 0.15 * params.v_max, return; end
    right = [v(2), -v(1)] / speed;
    v = v + bias * (speed / params.v_max) * right;
    s = norm(v);
    if s > params.v_max
        v = (params.v_max / s) * v;
    end
end

function neighbors = neighbor_list(i, X, V_cur, params)
% Collect nearby robots as ORCA neighbors with combined radius d_safe.

    N = size(X, 1);
    neighbors = struct('p', {}, 'v', {}, 'radius', {});
    count = 0;
    p_i = X(i, 1:2);
    range = params.neighbor_range;

    for j = 1:N
        if j == i, continue; end
        p_j = X(j, 1:2);
        if norm(p_j - p_i) > range, continue; end
        count = count + 1;
        neighbors(count).p = p_j;
        neighbors(count).v = V_cur(j, :);
        neighbors(count).radius = params.d_safe + params.orca.robot_buffer;
    end
end
