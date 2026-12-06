function plant = make_plant(kind, params)
% Plants implement X = reset(scn), X = step(U), close().
%   "kinematic" - ideal unicycle model integrated in MATLAB
%   "coppelia"  - dynamic differential-drive robots simulated by CoppeliaSim
    switch lower(string(kind))
        case "kinematic", plant = KinematicPlant(params);
        case "coppelia",  plant = CoppeliaPlant(params);
        otherwise, error('Unknown plant "%s".', kind);
    end
end
