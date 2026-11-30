function viewer = make_viewer(kind, params)
% Viewers implement init(scn), update(X, t), close().
    switch lower(string(kind))
        case "none",     viewer = [];
        case "matlab",   viewer = MatlabViewer(params);
        case "coppelia", viewer = CoppeliaViewer(params);
        otherwise, error('Unknown viewer "%s".', kind);
    end
end
