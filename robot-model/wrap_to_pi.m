function a = wrap_to_pi(a)
% WRAP_TO_PI  Wrap angles (rad) to [-pi, pi).
%
%   Named wrap_to_pi (not wrapToPi) so it does not depend on the
%   Mapping Toolbox.

    a = mod(a + pi, 2 * pi) - pi;

end
