function history = run_simulation(scn, method, params, viewer, plant)
% Closed loop: nominal_controller -> avoidance controller -> saturate -> plant.
% The plant is KinematicPlant (robot_model in MATLAB) by default, or
% CoppeliaPlant for physics-in-the-loop. Obstacles reach controllers as
% params.obstacles. The nominal controller steers each robot to its next
% waypoint (scn.waypoints, if any), then to its goal.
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

    if isfield(scn, 'waypoints'), wps = scn.waypoints; else, wps = cell(N, 1); end
    wp_next = ones(N, 1);

    U_prev = zeros(N, 2);
    for k = 1:K
        [targets, wp_next] = next_targets(X, scn.goals, wps, wp_next, params);
        U_nom = nominal_controller(X, targets, params);

        % Current per-robot targets (waypoint or goal) for controllers that
        % need the goal direction directly (ORCA preferred velocity).
        params.goals = targets;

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

function [targets, wp_next] = next_targets(X, goals, wps, wp_next, params)
% Current target per robot: its next unreached waypoint, else its goal.
    targets = goals;
    for i = 1:size(X, 1)
        wp = wps{i};
        while wp_next(i) <= size(wp, 1) && ...
              norm(X(i, 1:2) - wp(wp_next(i), :)) < params.waypoint_tolerance
            wp_next(i) = wp_next(i) + 1;
        end
        if wp_next(i) <= size(wp, 1), targets(i, :) = wp(wp_next(i), :); end
    end
end
