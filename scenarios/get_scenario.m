function scn = get_scenario(name, params, N)
% Returns scn with fields name, X0 (N x 3), goals (N x 2),
% obstacles (M x 3 [x y r]), waypoints (N x 1 cell of K x 2, visited in
% order before the goal; empty = go straight to the goal) and bounds.
    if nargin < 3, N = 4; end

    switch lower(string(name))
        case "crossing",       scn = crossing_scenario();
        case "exchange",       scn = position_exchange(N, params);
        case "narrow_passage", scn = narrow_passage();
        otherwise, error('Unknown scenario "%s".', name);
    end

    if ~isfield(scn, 'obstacles'), scn.obstacles = zeros(0, 3); end
    if ~isfield(scn, 'waypoints'), scn.waypoints = cell(size(scn.X0, 1), 1); end
    scn.name = string(name);
    pts = [scn.X0(:, 1:2); scn.goals];
    scn.bounds = [min(pts(:, 1)) - 1, max(pts(:, 1)) + 1, ...
                  min(pts(:, 2)) - 1, max(pts(:, 2)) + 1];
end
