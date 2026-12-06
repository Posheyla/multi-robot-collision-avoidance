function scn = narrow_passage()
% Four robots swap sides through a 1.2 m gap in a wall at x = 0.
    gap_half = 0.6;
    r_obs    = 0.1;
    y = (gap_half + r_obs):(2*r_obs):3.0;
    y = [-fliplr(y) y]';
    scn.obstacles = [zeros(size(y)) y r_obs*ones(size(y))];

    scn.X0    = [-2.5 0.6 0; -2.5 -0.6 0; 2.5 0.6 pi; 2.5 -0.6 pi];
    scn.goals = [ 2.5 0.6;    2.5 -0.6;  -2.5 0.6;   -2.5 -0.6];

    scn.waypoints = cell(4, 1);
    for i = 1:4
        s = sign(scn.goals(i, 1) - scn.X0(i, 1));   % +1: left to right
        scn.waypoints{i} = [-0.7*s 0; 0.7*s 0];
    end
end
