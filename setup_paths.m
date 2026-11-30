function setup_paths()
    root = fileparts(mfilename('fullpath'));
    for f = ["robot-model", "cbf-controller", "orca-controller", ...
             "scenarios", "simulation", "evaluation"]
        addpath(fullfile(root, f));
    end
end
