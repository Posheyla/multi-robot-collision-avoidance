
function history = run_simulation(scn, method, params, viewer, plant)
% RUN_SIMULATION
% Closed-loop multi-robot navigation simulation.
%
% Optional diagnostics:
%   params.collect_diagnostics = true
%
% Controller timing excludes diagnostic evaluation.

    if nargin < 4
        viewer = [];
    end

    if nargin < 5 || isempty(plant)
        plant = KinematicPlant(params);
    end

    if isa(plant, 'CoppeliaPlant') && ...
            isa(viewer, 'CoppeliaViewer')
        viewer = [];
    end

    %% 1. Select controller

    method = lower(string(method));

    switch method

        case "nominal"
            controller = @(X, U_nom, U_prev, p) U_nom;

        case "cbf"
            controller = @cbf_controller;

        case "orca"
            controller = @orca_controller;

        otherwise
            error('Unknown method "%s".', method);

    end

    params.obstacles = scn.obstacles;

    collectDiagnostics = ...
        isfield(params, 'collect_diagnostics') && ...
        params.collect_diagnostics;

    plant_cleaner = onCleanup(@() plant.close());

    %% 2. Controller warm-up

    params.goals = scn.goals;

    controller( ...
        scn.X0, ...
        nominal_controller(scn.X0, scn.goals, params), ...
        zeros(size(scn.X0,1),2), ...
        params);

    %% 3. Initialize simulation

    X = plant.reset(scn);

    N = size(X,1);
    K = params.max_steps;

    history.X = nan(N,3,K+1);
    history.U = nan(N,2,K);
    history.U_nom = nan(N,2,K);

    history.t = (0:K)' * params.dt;

    history.compute_time = nan(K,1);

    history.X(:,:,1) = X;

    %% 4. Diagnostic storage

    if collectDiagnostics

        D.wheel_speeds = nan(N,2,K);

        D.diagnostic_time = nan(K,1);

        D.command_difference = nan(K,1);

        D.constraints_checked = nan(N,K);

        D.input_saturation_change = nan(K,1);

        switch method

            case "orca"

                D.V_desired = nan(N,2,K);
                D.V_executable = nan(N,2,K);

                D.mapping_error = nan(N,K);

                D.min_residual_desired = nan(N,K);
                D.min_residual_executable = nan(N,K);

                D.desired_violations = zeros(N,K);
                D.executable_violations = zeros(N,K);

                D.mapping_induced_violations = zeros(N,K);

                D.mapping_induced_infeasible = false(N,K);

                D.at_rest = false(N,K);

            case "cbf"

                D.min_residual = nan(N,K);

                D.constraint_violations = zeros(N,K);

                D.active_constraints = zeros(N,K);

                D.fallback = false(N,K);

                D.exitflag = nan(N,K);

                D.control_correction = nan(N,2,K);

        end

    end

    %% 5. Initialize visualization

    if ~isempty(viewer)

        cleaner = onCleanup(@() viewer.close());

        viewer.init(scn);
        viewer.update(X,0);

    end

    %% 6. Initialize waypoint tracking

    if isfield(scn,'waypoints')
        wps = scn.waypoints;
    else
        wps = cell(N,1);
    end

    wp_next = ones(N,1);

    U_prev = zeros(N,2);

    %% 7. Closed-loop simulation

    for k = 1:K

        %% 7.1 Common nominal controller

        [targets, wp_next] = next_targets( ...
            X, scn.goals, wps, wp_next, params);

        U_nom = nominal_controller(X, targets, params);

        params.goals = targets;

        %% 7.2 Measure controller computation time

        t0 = tic;

        U = controller(X, U_nom, U_prev, params);

        history.compute_time(k) = toc(t0);

        %% 7.3 Collect optional diagnostics

        if collectDiagnostics

            td = tic;

            if method ~= "nominal"

                [U_check, stepD] = controller( ...
                    X, U_nom, U_prev, params);

                % Ensure diagnostics do not change the command
                D.command_difference(k) = ...
                    max(abs(U_check-U), [], 'all');

                assert(D.command_difference(k) < 1e-7, ...
                    'Diagnostic evaluation changed control.');

                D.constraints_checked(:,k) = ...
                    stepD.constraints_checked;

                switch method

                    case "orca"

                        D.V_desired(:,:,k) = ...
                            stepD.V_desired;

                        D.V_executable(:,:,k) = ...
                            stepD.V_executable;

                        D.mapping_error(:,k) = ...
                            stepD.mapping_error;

                        D.min_residual_desired(:,k) = ...
                            stepD.min_residual_desired;

                        D.min_residual_executable(:,k) = ...
                            stepD.min_residual_executable;

                        D.desired_violations(:,k) = ...
                            stepD.desired_violations;

                        D.executable_violations(:,k) = ...
                            stepD.executable_violations;

                        D.mapping_induced_violations(:,k) = ...
                            stepD.mapping_induced_violations;

                        D.mapping_induced_infeasible(:,k) = ...
                            stepD.mapping_induced_infeasible;

                        D.at_rest(:,k) = stepD.at_rest;

                    case "cbf"

                        D.min_residual(:,k) = ...
                            stepD.min_residual;

                        D.constraint_violations(:,k) = ...
                            stepD.constraint_violations;

                        D.active_constraints(:,k) = ...
                            stepD.active_constraints;

                        D.fallback(:,k) = ...
                            stepD.fallback;

                        D.exitflag(:,k) = ...
                            stepD.exitflag;

                        D.control_correction(:,:,k) = ...
                            stepD.control_correction;

                end

            end

            D.diagnostic_time(k) = toc(td);

        end

        %% 7.4 Apply common input saturation

        U_before = U;

        U = saturate_controls(U, params);

        if collectDiagnostics

            D.input_saturation_change(k) = ...
                max(abs(U-U_before), [], 'all');

            D.wheel_speeds(:,:,k) = ...
                body_to_wheel(U, params);

        end

        %% 7.5 Advance plant

        X = plant.step(U);

        %% 7.6 Store simulation history

        history.X(:,:,k+1) = X;

        history.U(:,:,k) = U;

        history.U_nom(:,:,k) = U_nom;

        U_prev = U;

        %% 7.7 Visualization

        if ~isempty(viewer)
            viewer.update(X,k*params.dt);
        end

        %% 7.8 Termination condition

        goalError = vecnorm( ...
            X(:,1:2)-scn.goals,2,2);

        if all(goalError < params.goal_tolerance)
            break;
        end

    end

    %% 8. Trim simulation history

    history.X = history.X(:,:,1:k+1);

    history.U = history.U(:,:,1:k);

    history.U_nom = history.U_nom(:,:,1:k);

    history.t = history.t(1:k+1);

    history.compute_time = ...
        history.compute_time(1:k);

    %% 9. Trim diagnostic history

    if collectDiagnostics

        fields = fieldnames(D);

        for j = 1:numel(fields)

            name = fields{j};

            value = D.(name);

            switch name

                case {"wheel_speeds", ...
                      "V_desired", ...
                      "V_executable", ...
                      "control_correction"}

                    D.(name) = value(:,:,1:k);

                case {"diagnostic_time", ...
                      "command_difference", ...
                      "input_saturation_change"}

                    D.(name) = value(1:k);

                otherwise

                    D.(name) = value(:,1:k);

            end

        end

        history.diagnostics = D;

    end

    %% 10. Store simulation metadata

    history.scenario = scn;

    history.method = string(method);

    history.params = params;

    history.plant = string(class(plant));

    if isprop(plant,'overruns')
        history.overruns = plant.overruns;
    end

end


function [targets, wp_next] = next_targets( ...
    X, goals, wps, wp_next, params)
% Current target per robot:
% next unreached waypoint or final goal.

    targets = goals;

    for i = 1:size(X,1)

        wp = wps{i};

        while wp_next(i) <= size(wp,1) && ...
                norm(X(i,1:2)-wp(wp_next(i),:)) ...
                < params.waypoint_tolerance

            wp_next(i) = wp_next(i)+1;

        end

        if wp_next(i) <= size(wp,1)

            targets(i,:) = wp(wp_next(i),:);

        end

    end

end
