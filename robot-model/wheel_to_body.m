function U = wheel_to_body(W, params)
% WHEEL_TO_BODY  Convert wheel speeds to body velocities [v, omega].
%
%   U = wheel_to_body(W, params)
%
%   Differential-drive Jacobian:
%       [v    ]   [ r/2   r/2 ] [omega_R]
%       [omega] = [ r/L  -r/L ] [omega_L]
%   with r = wheel_radius and L = wheel_base.
%
%   Inputs:
%       W - N x 2 [omega_R, omega_L]    wheel angular speeds (rad/s)
%   Output:
%       U - N x 2 [v, omega]            (m/s, rad/s)

    r = params.wheel_radius;
    L = params.wheel_base;

    wR = W(:, 1);
    wL = W(:, 2);

    U = [r * (wR + wL) / 2, r * (wR - wL) / L];

end
