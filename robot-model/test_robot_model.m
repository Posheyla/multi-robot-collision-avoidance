%% TEST_ROBOT_MODEL  Standalone checks for the robot-model module.
%
%   Run from anywhere:  run('robot-model/test_robot_model.m')
%   Each section asserts on a known answer and prints PASS; figures show
%   the trajectories so you can eyeball the behavior.

clear; clc; close all;

root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
setup_paths();
params = config();

tol = 1e-9;

%% 1. Kinematics: constant (v, omega) traces a circle of radius v/omega
v = 0.4; w = 0.8; R = v / w;                 % R = 0.5 m
T = 2 * pi / w;                              % one full lap
K = round(T / params.dt);

X = [0 0 0];                                 % start at origin facing +x
traj = zeros(K + 1, 3); traj(1, :) = X;
for k = 1:K
    X = robot_model(X, [v w], params);
    traj(k + 1, :) = X;
end

center = [0 R];                              % circle center for a left turn
radius_err = max(abs(vecnorm(traj(:, 1:2) - center, 2, 2) - R));
assert(radius_err < 1e-6, 'Circle radius error %.2e m', radius_err);
% K*dt is not exactly T, so allow the leftover fraction of a step
assert(norm(traj(end, 1:2)) < v * params.dt, 'Did not return to start after one lap');
fprintf('PASS 1: circle radius error = %.1e m\n', radius_err);

figure('Name', 'Test 1: circle'); plot(traj(:, 1), traj(:, 2), '.-');
axis equal; grid on; title(sprintf('v = %.1f, \\omega = %.1f  ->  R = %.2f m', v, w, R));

%% 2. Straight line (omega = 0) and command saturation
X = robot_model([0 0 pi/4], [0.3 0], params);
assert(norm(X(1:2) - 0.3 * params.dt * [cos(pi/4) sin(pi/4)]) < tol);

% Too fast forward + too fast turning -> clamped to v_max, omega_max
X = robot_model([0 0 0], [10 10], params);
assert(abs(X(3) - params.omega_max * params.dt) < tol, 'omega not saturated');
dist = norm(X(1:2));
assert(dist <= params.v_max * params.dt + tol, 'v not saturated');

% Negative v is not allowed (v_min = 0): robot must not move
X = robot_model([1 1 0], [-0.3 0], params);
assert(norm(X(1:2) - [1 1]) < tol, 'Robot reversed despite v_min = 0');
fprintf('PASS 2: straight line and saturation\n');

%% 3. Angle wrapping
assert(abs(wrap_to_pi(3*pi/2) - (-pi/2)) < tol);
assert(abs(wrap_to_pi(-3*pi/2) - (pi/2)) < tol);
assert(abs(wrap_to_pi(0.3 + 4*pi) - 0.3) < tol);
X = robot_model([0 0 pi - 0.01], [0 params.omega_max], params);
assert(X(3) >= -pi && X(3) < pi, 'theta not wrapped');
fprintf('PASS 3: angle wrapping\n');

%% 4. Differential-drive Jacobian (wheels <-> body)
r = params.wheel_radius; L = params.wheel_base;

W = body_to_wheel([0.5 0], params);          % straight: both wheels equal
assert(norm(W - [0.5/r 0.5/r]) < tol);

W = body_to_wheel([0 1], params);            % spin in place: opposite wheels
assert(norm(W - [L/2/r, -L/2/r]) < tol);

U_rand = [rand(20, 1) * params.v_max, (2*rand(20, 1) - 1) * params.omega_max];
U_back = wheel_to_body(body_to_wheel(U_rand, params), params);
assert(max(abs(U_back(:) - U_rand(:))) < tol, 'Jacobian round trip failed');
fprintf('PASS 4: wheel/body Jacobian\n');

%% 5. Nominal controller reaches the goal from any starting heading
goal = [2 1];
headings = linspace(-pi, pi, 9); headings(end) = [];

figure('Name', 'Test 5: nominal controller'); hold on; grid on; axis equal;
plot(goal(1), goal(2), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
t_reach = nan(size(headings));
for h = 1:numel(headings)
    X = [0 0 headings(h)];
    traj = X;
    for k = 1:params.max_steps
        U = nominal_controller(X, goal, params);
        X = robot_model(X, U, params);
        traj(end + 1, :) = X; %#ok<SAGROW>
        if norm(X(1:2) - goal) < params.goal_tolerance
            t_reach(h) = k * params.dt;
            break;
        end
    end
    plot(traj(:, 1), traj(:, 2));
end
assert(all(~isnan(t_reach)), 'Goal not reached from some heading');
title('Nominal controller from 8 starting headings');
fprintf('PASS 5: goal reached from all headings (%.1f - %.1f s)\n', ...
        min(t_reach), max(t_reach));

% At the goal the command must be exactly zero (no spinning in place)
U = nominal_controller([goal 0.7], goal, params);
assert(all(U == 0), 'Robot does not stop at goal');

%% 6. Desired velocity vector -> unicycle command (for ORCA)
U = velocity_to_unicycle([0 0 0], [0.3 0], params);       % already aligned
assert(norm(U - [0.3 0]) < tol);

U = velocity_to_unicycle([0 0 0], [0 0.3], params);       % 90 deg to the left
assert(abs(U(1)) < 1e-12 && abs(U(2) - params.omega_max) < tol);

U = velocity_to_unicycle([0 0 0], [0 0], params);         % no motion wanted
assert(all(U == 0));
fprintf('PASS 6: velocity_to_unicycle\n');

%% 7. Lookahead point Jacobian matches a finite difference
l = 0.1;
X = [0.5 -0.2 0.9];
U = [0.3 0.7];
[P0, J] = lookahead_point(X, l);

h = 1e-6;
p = struct('dt', h, 'v_min', -inf, 'v_max', inf, 'omega_max', inf);
P1 = lookahead_point(robot_model(X, U, p), l);
fd = (P1 - P0)' / h;
assert(norm(fd - J(:, :, 1) * U') < 1e-5, 'Lookahead Jacobian mismatch');
fprintf('PASS 7: lookahead point Jacobian\n');

%% 8. Baseline: two robots crossing with NO collision avoidance
scn  = get_scenario("crossing", params);
hist = run_simulation(scn, "Nominal", params, []);

N = size(hist.X, 1);
d_min = inf;
for k = 1:size(hist.X, 3)
    for i = 1:N
        for j = i+1:N
            d_min = min(d_min, norm(hist.X(i, 1:2, k) - hist.X(j, 1:2, k)));
        end
    end
end

figure('Name', 'Test 8: crossing, nominal only'); hold on; grid on; axis equal;
for i = 1:N
    plot(squeeze(hist.X(i, 1, :)), squeeze(hist.X(i, 2, :)), 'LineWidth', 1.5);
    plot(scn.goals(i, 1), scn.goals(i, 2), 'kx', 'MarkerSize', 10, 'LineWidth', 2);
end
title(sprintf('Nominal only: min distance %.3f m (d_{safe} = %.2f m)', d_min, params.d_safe));

fprintf('INFO 8: crossing without avoidance -> min distance %.3f m, d_safe %.2f m, %s\n', ...
        d_min, params.d_safe, ...
        string(ifelse(d_min < 2 * params.robot_radius, 'COLLISION (expected)', 'no collision')));

fprintf('\nAll robot-model tests passed.\n');

%% Local helper (must be at the end of a script file)
function out = ifelse(cond, a, b)
    if cond, out = a; else, out = b; end
end
