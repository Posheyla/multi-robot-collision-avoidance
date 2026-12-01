function X_next = robot_model(X, U, params)
% ROBOT_MODEL  Propagate differential-drive (unicycle) robots one time step.
%
%   X_next = robot_model(X, U, params)
%
%   Kinematics (per robot i):
%       x_dot     = v_i * cos(theta_i)
%       y_dot     = v_i * sin(theta_i)
%       theta_dot = omega_i
%
%   Inputs:
%       X      - N x 3 state matrix [x, y, theta]   (m, m, rad)
%       U      - N x 2 command matrix [v, omega]    (m/s, rad/s)
%       params - shared configuration struct (uses dt, v_min, v_max, omega_max)
%
%   Output:
%       X_next - N x 3 state after params.dt, theta wrapped to [-pi, pi)
%
%   Commands are saturated to the robot limits before integration, so any
%   controller output is made physically feasible here.
%
%   Integration is exact for constant (v, omega) over the step (the robot
%   follows a circular arc). For |omega| ~ 0 the straight-line limit is used.

    dt = params.dt;
    U  = saturate_controls(U, params);

    x  = X(:, 1);
    y  = X(:, 2);
    th = X(:, 3);
    v  = U(:, 1);
    w  = U(:, 2);

    th_next = th + w * dt;

    % Straight-line (midpoint) update, used when omega is ~0
    x_next = x + v .* dt .* cos(th + w * dt / 2);
    y_next = y + v .* dt .* sin(th + w * dt / 2);

    % Exact arc update where omega is not ~0
    arc = abs(w) > 1e-6;
    x_next(arc) = x(arc) + v(arc) ./ w(arc) .* (sin(th_next(arc)) - sin(th(arc)));
    y_next(arc) = y(arc) - v(arc) ./ w(arc) .* (cos(th_next(arc)) - cos(th(arc)));

    X_next = [x_next, y_next, wrap_to_pi(th_next)];

end
