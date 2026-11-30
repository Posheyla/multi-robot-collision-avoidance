function scn = position_exchange(N, params)
% N robots on a circle, each heading to the antipodal point.
    R     = max(2.0, 3 * params.d_safe * N / (2*pi));
    phi   = 2*pi * (0:N-1)' / N;
    start = R * [cos(phi) sin(phi)];

    scn.goals = -start;
    scn.X0    = [start, phi + pi];
end
