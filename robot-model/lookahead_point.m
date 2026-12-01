function [P, J] = lookahead_point(X, l)
% LOOKAHEAD_POINT  Point a distance l ahead of each robot, and its Jacobian.
%
%   [P, J] = lookahead_point(X, l)
%
%   For a unicycle, the time derivative of the robot center p = (x, y)
%   depends on v but not omega, so a CBF on the center position alone
%   can only slow the robot down, not steer it. The point
%
%       p_l = [x + l cos(theta), y + l sin(theta)]
%
%   has velocity
%
%       p_l_dot = J(theta) * [v; omega],
%       J(theta) = [cos(theta)  -l sin(theta);
%                   sin(theta)   l cos(theta)]
%
%   J is invertible for l > 0, so the CBF can treat p_l as a single
%   integrator and map the result back with [v; omega] = J \ p_l_dot.
%   Use a slightly larger d_safe to account for the offset l.
%
%   Inputs:
%       X - N x 3 state [x, y, theta]
%       l - lookahead distance (m), l > 0
%
%   Outputs:
%       P - N x 2 lookahead point positions
%       J - 2 x 2 x N Jacobians (J(:,:,i) for robot i)

    th = X(:, 3);
    N  = size(X, 1);

    P = X(:, 1:2) + l * [cos(th), sin(th)];

    J = zeros(2, 2, N);
    J(1, 1, :) =  cos(th);
    J(1, 2, :) = -l * sin(th);
    J(2, 1, :) =  sin(th);
    J(2, 2, :) =  l * cos(th);

end
