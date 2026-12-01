function U_nom = nominal_controller(X, goals, params)
% NOMINAL_CONTROLLER  Goal-seeking controller for differential-drive robots.
%
%   U_nom = nominal_controller(X, goals, params)
%
%   Drives each robot toward its goal, ignoring all other robots. The
%   collision-avoidance layer (CBF or ORCA) modifies this command afterwards.
%
%   Control law (per robot):
%       d       = || goal - p ||                       distance to goal
%       e_theta = wrap(atan2(gy - y, gx - x) - theta)  heading error
%       v       = k_v * d * max(cos(e_theta), 0)
%       omega   = k_omega * e_theta
%
%   The cos(e_theta) factor slows the robot when it is not facing the goal
%   (and stops forward motion when the goal is behind it), so it turns in
%   place first instead of driving in a wide loop. Inside goal_tolerance
%   the robot stops.
%
%   Inputs:
%       X      - N x 3 state matrix [x, y, theta]
%       goals  - N x 2 goal positions [gx, gy]
%       params - shared configuration struct (uses k_v, k_omega,
%                goal_tolerance, and the velocity limits)
%
%   Output:
%       U_nom  - N x 2 command matrix [v, omega], within the robot limits

    dp = goals - X(:, 1:2);
    d  = sqrt(sum(dp.^2, 2));

    heading_to_goal = atan2(dp(:, 2), dp(:, 1));
    e_theta = wrap_to_pi(heading_to_goal - X(:, 3));

    v = params.k_v * d .* max(cos(e_theta), 0);
    w = params.k_omega * e_theta;

    % Stop at the goal (avoids spinning on atan2 noise near d = 0)
    at_goal = d < params.goal_tolerance;
    v(at_goal) = 0;
    w(at_goal) = 0;

    U_nom = saturate_controls([v, w], params);

end
