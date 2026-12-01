
clear;
clc;
close all;

setup_paths();

params = config();

N = 4;

perturbations = [0 0.15 0.30];

seeds = 42:46;

results = [];
logs = {};

%% 1. Generate experiments

for q = 1:numel(perturbations)

    delta = perturbations(q);

    if delta == 0
        currentSeeds = seeds(1);
    else
        currentSeeds = seeds;
    end

    for seed = currentSeeds

        rng(seed);

        scn = get_scenario("exchange",params,N);

        X_original = scn.X0;

        %% 2. Perturb initial positions

        if delta > 0

            valid = false;

            for attempt = 1:100

                theta = 2*pi*rand(N,1);
                radius = delta*sqrt(rand(N,1));

                perturbation = radius .* ...
                    [cos(theta),sin(theta)];

                scn.X0(:,1:2) = ...
                    X_original(:,1:2) + perturbation;

                minInitialDistance = inf;

                for i = 1:N-1
                    for j = i+1:N

                        d = norm( ...
                            scn.X0(i,1:2) ...
                            -scn.X0(j,1:2));

                        minInitialDistance = ...
                            min(minInitialDistance,d);

                    end
                end

                if minInitialDistance >= params.d_safe

                    valid = true;
                    break;

                end

            end

            assert(valid, ...
                'Unable to generate safe initial positions.');

            % Align each robot toward its original goal

            dp = scn.goals-scn.X0(:,1:2);

            scn.X0(:,3) = atan2(dp(:,2),dp(:,1));

        end

        fprintf('\n===== DELTA %.2f | SEED %d =====\n', ...
            delta,seed);

        %% 3. Run CBF simulation

        history = run_simulation( ...
            scn,"CBF",params,[]);

        X = history.X;
        K = size(X,3);

        %% 4. Safety evaluation

        minDist = inf;
        violations = 0;

        for k = 1:K
            for i = 1:N-1
                for j = i+1:N

                    d = norm( ...
                        X(i,1:2,k)-X(j,1:2,k));

                    minDist = min(minDist,d);

                    if d < params.d_safe-1e-6
                        violations = violations+1;
                    end

                end
            end
        end

        %% 5. Navigation performance

        goalErrors = vecnorm( ...
            X(:,1:2,end)-scn.goals,2,2);

        reached = goalErrors < params.goal_tolerance;

        completion = 100*mean(reached);

        pathLengths = sum( ...
            vecnorm(diff(X(:,1:2,:),1,3),2,2),3);

        %% 6. Detect terminal stagnation

        % Last 5 seconds of simulated commands

        numTail = min( ...
            round(5/params.dt), ...
            size(history.U,3));

        Utail = history.U(:,:,end-numTail+1:end);

        stopped = ...
            max(abs(Utail(:,1,:)),[],3) < 0.01 & ...
            max(abs(Utail(:,2,:)),[],3) < 0.02;

        deadlocked = any(stopped & ~reached);

        %% 7. Computational performance

        runtime = 1000*history.compute_time;

        deadlineMisses = ...
            100*mean(runtime > 1000*params.dt);

        %% 8. Store results

        results(end+1,:) = [
            delta, ...
            seed, ...
            minDist, ...
            violations, ...
            completion, ...
            mean(goalErrors), ...
            mean(pathLengths), ...
            history.t(end), ...
            double(deadlocked), ...
            mean(runtime), ...
            prctile(runtime,95), ...
            deadlineMisses
        ];

        logs{end+1,1} = history;

        fprintf('Minimum distance: %.6f m\n',minDist);
        fprintf('Safety violations: %d\n',violations);
        fprintf('Goals reached: %d/%d\n',sum(reached),N);
        fprintf('Terminal deadlock indicator: %d\n',deadlocked);
        fprintf('Mean runtime: %.3f ms\n',mean(runtime));

    end

end

%% 9. Results table

T = array2table(results, ...
    'VariableNames',{ ...
    'Perturbation', ...
    'Seed', ...
    'MinDistance', ...
    'Violations', ...
    'GoalCompletion_pct', ...
    'MeanGoalError', ...
    'MeanPathLength', ...
    'SimulationTime', ...
    'Deadlock', ...
    'MeanRuntime_ms', ...
    'P95Runtime_ms', ...
    'DeadlineMisses_pct'});

disp(T);

%% 10. Aggregate results

summary = zeros(numel(perturbations),6);

for q = 1:numel(perturbations)

    idx = T.Perturbation == perturbations(q);

    summary(q,:) = [
        perturbations(q), ...
        mean(T.GoalCompletion_pct(idx)), ...
        100*mean(T.Deadlock(idx)), ...
        min(T.MinDistance(idx)), ...
        sum(T.Violations(idx)), ...
        mean(T.MeanRuntime_ms(idx))
    ];

end

S = array2table(summary, ...
    'VariableNames',{ ...
    'Perturbation', ...
    'MeanCompletion_pct', ...
    'DeadlockRate_pct', ...
    'WorstMinDistance', ...
    'TotalViolations', ...
    'MeanRuntime_ms'});

fprintf('\n===== AGGREGATE RESULTS =====\n');

disp(S);

%% 11. Visualization

figure('Name','CBF Asymmetry Analysis');

tiledlayout(2,2);

nexttile;

bar(S.Perturbation,S.MeanCompletion_pct);
ylim([0 105]);
xlabel('Perturbation [m]');
ylabel('Goal completion [%]');
title('Navigation performance');
grid on;

nexttile;

bar(S.Perturbation,S.DeadlockRate_pct);
ylim([0 105]);
xlabel('Perturbation [m]');
ylabel('Deadlock rate [%]');
title('Deadlock sensitivity');
grid on;

nexttile;

plot(S.Perturbation,S.WorstMinDistance, ...
    '-o','LineWidth',2);

hold on;

yline(params.d_safe,'r--','Safety threshold');

xlabel('Perturbation [m]');
ylabel('Minimum distance [m]');
title('Safety performance');
grid on;

nexttile;

plot(S.Perturbation,S.MeanRuntime_ms, ...
    '-o','LineWidth',2);

xlabel('Perturbation [m]');
ylabel('Runtime [ms]');
title('Computational performance');
grid on;

%% 12. Save results

if ~exist('results','dir')
    mkdir('results');
end

writetable(T,'results/cbf_asymmetry.csv');

writetable(S,'results/cbf_asymmetry_summary.csv');

save('results/cbf_asymmetry.mat', ...
    'T','S','logs','params');

fprintf('\nResults saved successfully.\n');
