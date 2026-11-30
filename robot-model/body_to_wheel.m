function W = body_to_wheel(U, params)
% BODY_TO_WHEEL  Convert body velocities [v, omega] to wheel speeds.
%
%   W = body_to_wheel(U, params)
%
%   Inverse of the differential-drive Jacobian:
%       omega_R = (v + omega * L / 2) / r
%       omega_L = (v - omega * L / 2) / r
%   with r = wheel_radius and L = wheel_base.
%
%   Inputs:
%       U - N x 2 [v, omega]            (m/s, rad/s)
%   Output:
%       W - N x 2 [omega_R, omega_L]    wheel angular speeds (rad/s)
%
%   Useful for CoppeliaSim, where the robots are driven by wheel joint
%   velocities.

    r = params.wheel_radius;
    L = params.wheel_base;

    v = U(:, 1);
    w = U(:, 2);

    W = [(v + w * L / 2) / r, (v - w * L / 2) / r];

end
