function V = unicycle_to_velocity(X, U)
% UNICYCLE_TO_VELOCITY  Map unicycle [v, omega] to world-frame [vx, vy].
%
%   V = unicycle_to_velocity(X, U)
%
%   Uses only the linear speed: V = v * [cos(theta), sin(theta)].
%   Angular rate is ignored (ORCA plans in holonomic velocity space).
%
%   Inputs:
%       X - N x 3 [x, y, theta]
%       U - N x 2 [v, omega]
%   Output:
%       V - N x 2 [vx, vy]

    V = [U(:, 1) .* cos(X(:, 3)), U(:, 1) .* sin(X(:, 3))];
end
