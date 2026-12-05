clear;
clc;
close all;

setup_paths();

params = config();

robotCounts = [2 4 8 16 32];

results = zeros(numel(robotCounts),10);

logs = cell(numel(robotCounts),1);

for q = 1:numel(robotCounts)

    N = robotCounts(q);

    fprintf('\n===== TEST: %d ROBOTS =====\n',N);

    rng(params.seed);

    scn = get_scenario("exchange",params,N);

    % Run without visualization
    history = run_simulation( ...
        scn,"CBF",params,[]);

    logs{q} = history;

    X = history.X;

    K = size(X,3);

    minDist = inf;

    violations = 0;

    %% Pairwise safety evaluation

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

    %% Goal completion

    goalErrors = vecnorm( ...
        X(:,1:2,end)-scn.goals,2,2);

    reached = sum( ...
        goalErrors < params.goal_tolerance);

    %% Computational performance

    runtime = history.compute_time*1000;

    deadline = params.dt*1000;

    deadlineMisses = ...
        100*mean(runtime > deadline);

    %% Store results

    results(q,:) = [
        N, ...
        N*(N-1)/2, ...
        minDist, ...
        violations, ...
        100*reached/N, ...
        mean(runtime), ...
        median(runtime), ...
        prctile(runtime,95), ...
        max(runtime), ...
        deadlineMisses
    ];

    fprintf('Minimum distance: %.6f m\n',minDist);
    fprintf('Safety violations: %d\n',violations);
    fprintf('Goals reached: %d/%d\n',reached,N);
    fprintf('Mean runtime: %.3f ms\n',mean(runtime));
    fprintf('Deadline misses: %.2f %%\n',deadlineMisses);

end

%% Results table

T = array2table(results, ...
    'VariableNames',{ ...
    'Robots', ...
    'Pairs', ...
    'MinDistance', ...
    'Violations', ...
    'GoalCompletion_pct', ...
    'Mean_ms', ...
    'Median_ms', ...
    'P95_ms', ...
    'Max_ms', ...
    'DeadlineMisses_pct'});

disp(T);

%% Visualization

figure('Name','CBF Scalability Analysis');

tiledlayout(2,2);

nexttile;

plot(T.Robots,T.Mean_ms,'-o','LineWidth',2);
hold on;
plot(T.Robots,T.P95_ms,'-s','LineWidth',2);
plot(T.Robots,T.Max_ms,'-^','LineWidth',2);
yline(params.dt*1000,'r--','Deadline');

xlabel('Number of robots');
ylabel('Runtime [ms]');
title('Computational scalability');
legend('Mean','P95','Maximum','Deadline');
grid on;

nexttile;

plot(T.Robots,T.MinDistance,'-o','LineWidth',2);
hold on;
yline(params.d_safe,'r--','Safety threshold');

xlabel('Number of robots');
ylabel('Minimum distance [m]');
title('Safety performance');
grid on;

nexttile;

bar(T.Robots,T.GoalCompletion_pct);
ylim([0 100]);

xlabel('Number of robots');
ylabel('Goal completion [%]');
title('Navigation performance');
grid on;

nexttile;

bar(T.Robots,T.DeadlineMisses_pct);

xlabel('Number of robots');
ylabel('Deadline misses [%]');
title('Real-time performance');
grid on;

%% Save results

if ~exist('results','dir')
    mkdir('results');
end

writetable(T,'results/cbf_scalability.csv');

save('results/cbf_scalability.mat', ...
    'T','logs','params');

fprintf('\nResults saved successfully.\n');