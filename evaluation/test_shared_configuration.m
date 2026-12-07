clear;
clc;

setup_paths();

params = config();

%% 1. Common initial conditions

X = [
    -1.0, 0.0, 0;
     1.0, 0.0, pi
];

U_nom = [
    0.5, 0;
    0.5, 0
];

U_prev = U_nom;

params.goals = [
     2.0, 0.0;
    -2.0, 0.0
];

params.obstacles = [
    0.0, 0.0, 0.10
];

%% 2. Common physical safety requirements

dSafe = params.d_safe;

rObstacle = params.obstacles(1,3);

margin = params.obstacle_safety_margin;

ell = params.cbf.lookahead;

Drr_ORCA = dSafe + params.orca.robot_buffer;
Drr_CBF = dSafe + 2*ell;

Dro_ORCA = params.robot_radius ...
         + rObstacle ...
         + params.orca.obstacle_margin;

Dro_CBF = params.robot_radius ...
        + rObstacle ...
        + margin ...
        + ell;

%% 3. Validate matched configuration

tol = 1e-8;

assert(params.comparison_mode == "matched");

assert(abs(Drr_ORCA - dSafe) < tol);

assert(abs(Drr_CBF - 2*ell - dSafe) < tol);

assert(abs(params.orca.obstacle_margin ...
    - margin) < tol);

assert(abs(Dro_CBF - ell - Dro_ORCA) < tol);

%% 4. Compute control commands

U_ORCA = orca_controller( ...
    X, U_nom, U_prev, params);

U_CBF = cbf_controller( ...
    X, U_nom, U_prev, params);

%% 5. Validate common input constraints

methods = ["ORCA", "CBF"];

controls = {U_ORCA, U_CBF};

valid = false(2,1);

for k = 1:2

    U = controls{k};

    finiteCommands = all(isfinite(U), 'all');

    validLinear = all( ...
        U(:,1) >= params.v_min - tol & ...
        U(:,1) <= params.v_max + tol);

    validAngular = all( ...
        abs(U(:,2)) <= params.omega_max + tol);

    valid(k) = finiteCommands ...
            && validLinear ...
            && validAngular;

end

%% 6. Display configuration

fprintf('\n===== SHARED SAFETY CONFIGURATION =====\n');

fprintf('Comparison mode: %s\n', ...
    char(params.comparison_mode));

fprintf('Physical robot separation: %.3f m\n', ...
    dSafe);

fprintf('Physical obstacle margin: %.3f m\n', ...
    margin);

fprintf('\nRobot-robot thresholds:\n');

fprintf('ORCA: %.3f m\n', Drr_ORCA);
fprintf('CBF:  %.3f m\n', Drr_CBF);

fprintf('\nRobot-obstacle thresholds:\n');

fprintf('ORCA: %.3f m\n', Dro_ORCA);
fprintf('CBF:  %.3f m\n', Dro_CBF);

%% 7. Display commands

fprintf('\n===== CONTROL COMMANDS =====\n');

fprintf('\nNominal control:\n');
disp(U_nom);

fprintf('ORCA control:\n');
disp(U_ORCA);

fprintf('CBF control:\n');
disp(U_CBF);

%% 8. Validation summary

fprintf('\n===== VALIDATION SUMMARY =====\n');

disp(table(methods', valid, ...
    'VariableNames', ...
    {'Method','ValidInputConstraints'}));

assert(all(valid), ...
    'One or more controllers violated input bounds.');

fprintf('\nSHARED CONFIGURATION TEST PASSED\n');
