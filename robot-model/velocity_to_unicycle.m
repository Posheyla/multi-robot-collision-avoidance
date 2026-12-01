function U = velocity_to_unicycle(X, V_des, params)
% VELOCITY_TO_UNICYCLE  Convert desired planar velocities to [v, omega].
%
%   U = velocity_to_unicycle(X, V_des, params)
%
%   ORCA (and other holonomic planners) output a desired world-frame
%   velocity vector (vx, vy). A differential-drive robot cannot move
%   sideways, so this maps that vector to feasible unicycle commands:
%
%       e     = wrap(atan2(vy, vx) - theta)   angle between vector and heading
%       v     = ||V_des|| * max(cos(e), 0)    forward part of the vector only
%       omega = k_omega * e                   turn toward the vector
%
%   Inputs:
%       X      - N x 3 state [x, y, theta]
%       V_des  - N x 2 desired world-frame velocity [vx, vy] (m/s)
%       params - shared configuration struct (uses k_omega and limits)
%
%   Output:
%       U      - N x 2 [v, omega], within the robot limits

    speed = sqrt(sum(V_des.^2, 2));
    e = wrap_to_pi(atan2(V_des(:, 2), V_des(:, 1)) - X(:, 3));

    v = speed .* max(cos(e), 0);
    w = params.k_omega * e;

    % No desired motion: hold still instead of turning toward atan2(0, 0)
    still = speed < 1e-6;
    w(still) = 0;

    U = saturate_controls([v, w], params);

end
