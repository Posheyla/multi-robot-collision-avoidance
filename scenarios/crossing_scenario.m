function scn = crossing_scenario()
% Two robots on perpendicular paths meeting at the origin.
    scn.X0    = [-2 0 0; 0 -2 pi/2];
    scn.goals = [ 2 0;   0  2];
end
