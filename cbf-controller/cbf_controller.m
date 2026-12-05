
function U = cbf_controller(X, U_nom, U_prev, params)
% CBF_CONTROLLER
% Decentralized reciprocal CBF-QP for differential-drive robots.
%
% X      : N x 3 [x, y, theta]
% U_nom  : N x 2 [v, omega]
% U_prev : N x 2 previous control (unused)
% U      : N x 2 filtered control

%% 1. Parameters

N = size(X, 1);

gamma = params.cbf.gamma;
ell = params.cbf.lookahead;

rRobot = params.robot_radius;
margin = params.safety_margin;

Drr = params.d_safe + 2*ell;

tol = params.cbf.feas_tol;

U = zeros(N, 2);

%% 2. Look-ahead points and Jacobians

[Q, J] = lookahead_point(X, ell);

%% 3. Input bounds

lb = [
    params.v_min;
    -params.omega_max
];

ub = [
    params.v_max;
    params.omega_max
];

%% 4. QP objective weights

W = diag([
    params.cbf.weight_v, ...
    params.cbf.weight_omega
]);

options = optimoptions( ...
    'quadprog', ...
    'Display', 'off', ...
    'ConstraintTolerance', tol);

%% 5. Static obstacles

obstacles = zeros(0, 3);

if isfield(params, 'obstacles')
    obstacles = params.obstacles;
end

%% 6. Decentralized optimization

for i = 1:N

    qi = Q(i, :)';
    Ji = J(:, :, i);

    uiNom = U_nom(i, :)';

    %% 6.0 Symmetry breaking (right-hand rule)
    % In a head-on encounter delta is parallel to the heading, so omega has
    % no effect on any constraint (delta'*Ji(:,2) = 0) and the QP only
    % brakes: symmetric scenarios end in deadlock. Bias the nominal turn
    % rate clockwise when another robot is close ahead, so every robot
    % turns the same way and they pass each other.

    if params.cbf.bias_omega > 0

        heading = [cos(X(i, 3)); sin(X(i, 3))];

        for j = 1:N

            if i == j
                continue;
            end

            rel = X(j, 1:2)' - X(i, 1:2)';
            dist = norm(rel);

            ahead = heading'*rel/dist;   % cosine of the bearing to j

            closeness = (params.cbf.bias_range - dist) / ...
                        (params.cbf.bias_range - params.d_safe);

            weight = max(ahead, 0) * min(max(closeness, 0), 1);

            uiNom(2) = uiNom(2) - params.cbf.bias_omega*weight;

        end

        uiNom(2) = min(max(uiNom(2), -params.omega_max), params.omega_max);

    end

    A = zeros(0, 2);
    b = zeros(0, 1);

    %% 6.1 Robot-robot CBF constraints

    for j = 1:N

        if i == j
            continue;
        end

        centerDistance = norm( ...
            X(i, 1:2) - X(j, 1:2));

        if centerDistance > params.neighbor_range
            continue;
        end

        qj = Q(j, :)';

        delta = qi - qj;

        h = delta'*delta - Drr^2;

        % Reciprocal CBF:
        % 2*delta'*Ji*ui >= -gamma*h/2

        A(end+1, :) = -2*delta'*Ji;

        b(end+1, 1) = 0.5*gamma*h;

    end

    %% 6.2 Robot-obstacle CBF constraints

    for k = 1:size(obstacles, 1)

        ck = obstacles(k, 1:2)';
        rk = obstacles(k, 3);

        Dro = rRobot + rk + margin + ell;

        delta = qi - ck;

        h = delta'*delta - Dro^2;

        % Static obstacle CBF:
        % 2*delta'*Ji*ui >= -gamma*h

        A(end+1, :) = -2*delta'*Ji;

        b(end+1, 1) = gamma*h;

    end

        %% 6.3 Solve local quadratic program

    if isempty(A)

        % No safety constraints: use nominal control
        ui = min(max(uiNom, lb), ub);

    else

        f = -W*uiNom;

        [ui, ~, exitflag, output] = quadprog( ...
            W, f, ...
            A, b, ...
            [], [], ...
            lb, ub, ...
            [], options);

        %% 6.4 Validate solution

        valid = exitflag > 0 && ...
            ~isempty(ui) && ...
            all(isfinite(ui));

        if valid

            valid = all(A*ui <= b + tol) && ...
                    all(ui >= lb - tol) && ...
                    all(ui <= ub + tol);

        end

        %% 6.5 Feasible fallback

        if ~valid

            uStop = zeros(2,1);

            stopFeasible = ...
                all(A*uStop <= b + tol) && ...
                all(uStop >= lb - tol) && ...
                all(uStop <= ub + tol);

            if stopFeasible

                ui = uStop;

                warning('CBF:Fallback', ...
                    'Robot %d: feasible stop applied.', i);

            else

                fprintf('Robot: %d\n', i);
                fprintf('Exitflag: %d\n', exitflag);
                disp(output.message);

                error('CBF:Infeasible', ...
                    'Robot %d: no validated safe control.', i);

            end

        end

    end

    %% 6.6 Store control

    U(i,:) = ui';

end

end