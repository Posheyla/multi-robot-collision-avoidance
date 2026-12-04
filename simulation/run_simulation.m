function history = run_simulation(scn, method, params, viewer, plant)
% Closed loop: nominal_controller -> avoidance controller -> saturate -> plant.
% The plant is KinematicPlant (robot_model in MATLAB) by default, or
% CoppeliaPlant for physics-in-the-loop. Obstacles reach controllers as
% params.obstacles.
    if nargin < 4, viewer = []; end
    if nargin < 5 || isempty(plant), plant = KinematicPlant(params); end
    if isa(plant, 'CoppeliaPlant') && isa(viewer, 'CoppeliaViewer')
        viewer = [];   % the physics plant already renders in CoppeliaSim
    end

    switch lower(string(method))
        case "nominal", controller = @(X, U_nom, U_prev, p) U_nom;
        case "cbf",     controller = @cbf_controller;
        case "orca",    controller = @orca_controller;
        otherwise, error('Unknown method "%s".', method);
    end
    params.obstacles = scn.obstacles;

    % Warm up the controller (quadprog's first call takes ~0.6 s) so it does
    % not stall the first step of a real-time run.
    controller(scn.X0, nominal_controller(scn.X0, scn.goals, params), ...
               zeros(size(scn.X0, 1), 2), params);

    plant_cleaner = onCleanup(@() plant.close()); %#ok<NASGU>
    X  = plant.reset(scn);   % measured initial poses
    N  = size(X, 1);
    K  = params.max_steps;

    history.X            = nan(N, 3, K + 1);
    history.U            = nan(N, 2, K);
    history.t            = (0:K)' * params.dt;
    history.compute_time = nan(K, 1);
    history.X(:, :, 1)   = X;

    if ~isempty(viewer)
        cleaner = onCleanup(@() viewer.close()); %#ok<NASGU>
        viewer.init(scn);
        viewer.update(X, 0);
    end

    U_prev = zeros(N, 2);
    for k = 1:K
        U_nom = nominal_controller(X, scn.goals, params);

        t0 = tic;
        U = controller(X, U_nom, U_prev, params);
        history.compute_time(k) = toc(t0);

        U = saturate_controls(U, params);
        X = plant.step(U);

        history.X(:, :, k + 1) = X;
        history.U(:, :, k)     = U;
        U_prev = U;

        if ~isempty(viewer), viewer.update(X, k * params.dt); end
        if all(vecnorm(X(:, 1:2) - scn.goals, 2, 2) < params.goal_tolerance), break; end
    end

    history.X            = history.X(:, :, 1:k + 1);
    history.U            = history.U(:, :, 1:k);
    history.t            = history.t(1:k + 1);
    history.compute_time = history.compute_time(1:k);
    history.scenario     = scn;
    history.method       = string(method);
    history.params       = params;
    history.plant        = string(class(plant));
    if isprop(plant, 'overruns'), history.overruns = plant.overruns; end
end
