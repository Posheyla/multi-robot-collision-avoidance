function U = orca_controller(X, U_nom, U_prev, params)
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
        V_new(i, :) = orca_lp_2d(V_pref(i, :), normals, offsets, params.v_max);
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
end

function V_pref = preferred_velocity(X, U_nom, params)
% Goal-directed holonomic preferred velocity recovered from U_nom.
% Nominal law: omega = k_omega * e_theta, v = k_v * d * max(cos(e_theta), 0).
% A small right-hand bias breaks symmetric ORCA deadlocks (exchange, etc.).

    e_theta = U_nom(:, 2) / max(params.k_omega, 1e-9);
    heading_goal = X(:, 3) + e_theta;

    c = cos(e_theta);
    speed = zeros(size(e_theta));
    facing = c > 1e-3;
    speed(facing) = U_nom(facing, 1) ./ c(facing);          % ~ k_v * d
    speed(~facing) = params.v_max;                          % want progress toward goal
    speed = min(max(speed, 0), params.v_max);

    % Fully stopped nominal (at goal): preferred velocity zero
    stopped = (abs(U_nom(:, 1)) < 1e-9) & (abs(U_nom(:, 2)) < 1e-9);
    speed(stopped) = 0;

    V_pref = [speed .* cos(heading_goal), speed .* sin(heading_goal)];

    % Right-hand passing bias (perpendicular to preferred direction).
    % Scaled by speed so it vanishes near the goal and does not cause orbiting.
    if isfield(params, 'orca') && isfield(params.orca, 'right_bias')
        bias = params.orca.right_bias;
    else
        bias = 0.1;  % [m/s] at full preferred speed
    end
    for i = 1:size(V_pref, 1)
        if speed(i) < 0.15 * params.v_max, continue; end
        right = [V_pref(i, 2), -V_pref(i, 1)];
        rn = norm(right);
        if rn < 1e-12, continue; end
        bias_i = bias * (speed(i) / params.v_max);
        V_pref(i, :) = V_pref(i, :) + (bias_i / rn) * right;
        s = norm(V_pref(i, :));
        if s > params.v_max
            V_pref(i, :) = (params.v_max / s) * V_pref(i, :);
        end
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
        neighbors(count).radius = params.d_safe + 0.01;  % small buffer above d_safe
    end
end
