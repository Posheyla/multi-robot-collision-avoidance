
%% GENERAL CBF PERFORMANCE EVALUATION

X = history.X;

N = size(X,1);
K = size(X,3);

params = history.params;

pairs = nchoosek(1:N,2);

numPairs = size(pairs,1);

D = zeros(numPairs,K);

%% 1. Inter-robot distances

for k = 1:K

    for j = 1:numPairs

        i1 = pairs(j,1);
        i2 = pairs(j,2);

        D(j,k) = norm( ...
            X(i1,1:2,k)-X(i2,1:2,k));

    end

end

minDistance = min(D,[],'all');

minDistanceTime = min(D,[],1);

violations = sum( ...
    D < params.d_safe-1e-6,'all');

%% 2. Goal reaching

goalError = vecnorm( ...
    X(:,1:2,end)-history.scenario.goals, ...
    2,2);

reached = goalError < params.goal_tolerance;

%% 3. Path length

pathLength = zeros(N,1);

for i = 1:N

    trajectory = reshape(X(i,1:2,:),2,[]);

    increments = diff(trajectory,1,2);

    pathLength(i) = sum(vecnorm(increments,2,1));

end

%% 4. Computational performance

runtime = 1000*history.compute_time;

deadline = 1000*params.dt;

deadlineMisses = 100*mean(runtime > deadline);

%% 5. Print results

fprintf('\n===== CBF PERFORMANCE =====\n');

fprintf('Number of robots: %d\n',N);

fprintf('Number of robot pairs: %d\n',numPairs);

fprintf('Minimum distance: %.6f m\n',minDistance);

fprintf('Safety threshold: %.6f m\n',params.d_safe);

fprintf('Safety violations: %d\n',violations);

fprintf('Simulation time: %.2f s\n',history.t(end));

fprintf('Goals reached: %d/%d\n',sum(reached),N);

fprintf('Mean path length: %.4f m\n',mean(pathLength));

fprintf('Mean runtime: %.3f ms\n',mean(runtime));

fprintf('Median runtime: %.3f ms\n',median(runtime));

fprintf('P95 runtime: %.3f ms\n',prctile(runtime,95));

fprintf('Maximum runtime: %.3f ms\n',max(runtime));

fprintf('Deadline misses: %.2f %%\n',deadlineMisses);

disp(table((1:N)',goalError,pathLength,reached, ...
    'VariableNames', ...
    {'Robot','GoalError','PathLength','Reached'}));

%% 6. Combined results figure

figure('Name','CBF Performance Validation', ...
    'Color','w');

tiledlayout(2,2);

% Minimum inter-robot distance

nexttile;

plot(history.t,minDistanceTime,'LineWidth',1.8);

hold on;

yline(params.d_safe,'r--','Safety threshold');

grid on;

xlabel('Time [s]');
ylabel('Distance [m]');
title('Minimum inter-robot distance');

% Linear velocities

nexttile;

hold on;

for i = 1:N

    plot(history.t(1:end-1), ...
        squeeze(history.U(i,1,:)), ...
        'LineWidth',1.3);

end

grid on;

xlabel('Time [s]');
ylabel('Velocity [m/s]');
title('Robot linear velocities');

% Angular velocities

nexttile;

hold on;

for i = 1:N

    plot(history.t(1:end-1), ...
        squeeze(history.U(i,2,:)), ...
        'LineWidth',1.3);

end

grid on;

xlabel('Time [s]');
ylabel('Angular velocity [rad/s]');
title('Robot angular velocities');

% Computational performance

nexttile;

plot(history.t(1:end-1),runtime, ...
    'LineWidth',1.3);

hold on;

yline(deadline,'r--','Deadline');

grid on;

xlabel('Time [s]');
ylabel('Runtime [ms]');
title('Computational performance');

sgtitle('Decentralized CBF-QP Evaluation');
