function plot_metrics(histories, metrics_list)
% PLOT_METRICS  Trajectory and comparison plots for one or more runs.
%
%   plot_metrics(history)
%   plot_metrics(histories, metrics_list)
%
%   histories    - one history struct, or a cell array of histories
%   metrics_list - optional cell array of compute_metrics results (same length)

    if ~iscell(histories)
        histories = {histories};
    end
    R = numel(histories);

    if nargin < 2 || isempty(metrics_list)
        metrics_list = cell(R, 1);
        for r = 1:R
            metrics_list{r} = compute_metrics(histories{r});
        end
    elseif ~iscell(metrics_list)
        metrics_list = {metrics_list};
    end

    colors = lines(max(R, 1));

    % --- Trajectories ---
    figure('Name', 'Trajectories', 'Color', 'w');
    hold on; axis equal; grid on;
    xlabel('x [m]'); ylabel('y [m]');
    title('Robot trajectories');

    for r = 1:R
        h = histories{r};
        X = h.X;
        N = size(X, 1);
        goals = h.scenario.goals;
        c = colors(r, :);

        for i = 1:N
            traj = squeeze(X(i, 1:2, :)).';
            plot(traj(:, 1), traj(:, 2), '-', 'Color', c, 'LineWidth', 1.5);
            plot(X(i, 1, 1), X(i, 2, 1), 'o', 'Color', c, 'MarkerFaceColor', c);
            plot(goals(i, 1), goals(i, 2), 'x', 'Color', c, 'MarkerSize', 10, 'LineWidth', 1.5);
        end

        if isfield(h.scenario, 'obstacles') && ~isempty(h.scenario.obstacles)
            obs = h.scenario.obstacles;
            for m = 1:size(obs, 1)
                draw_circle(obs(m, 1), obs(m, 2), obs(m, 3), [0.5 0.5 0.5]);
            end
        end
    end
    if R == 1
        legend(string(histories{1}.method), 'Location', 'best');
    else
        legs = strings(R, 1);
        for r = 1:R
            legs(r) = metrics_list{r}.method + " / " + metrics_list{r}.scenario;
        end
        % One legend entry per run via dummy plots
        for r = 1:R
            plot(nan, nan, '-', 'Color', colors(r, :), 'LineWidth', 1.5, ...
                 'DisplayName', legs(r));
        end
        legend('show', 'Location', 'best');
    end

    % --- Min inter-robot distance over time ---
    figure('Name', 'Min robot distance', 'Color', 'w');
    hold on; grid on;
    xlabel('t [s]'); ylabel('min inter-robot distance [m]');
    title('Minimum separation vs time');
    d_safe = metrics_list{1}.d_safe;
    for r = 1:R
        h = histories{r};
        m = metrics_list{r};
        plot(h.t, m.min_dist_trace, '-', 'Color', colors(r, :), 'LineWidth', 1.5, ...
             'DisplayName', string(m.method));
    end
    yline(d_safe, '--k', 'DisplayName', 'd_{safe}');
    legend('Location', 'best');

    % --- Comparison bars when multiple runs ---
    if R >= 2
        figure('Name', 'Metric comparison', 'Color', 'w');
        labels = strings(R, 1);
        path_len = zeros(R, 1);
        comp_ms  = zeros(R, 1);
        t_goal   = zeros(R, 1);
        for r = 1:R
            m = metrics_list{r};
            labels(r) = m.method + ":" + m.scenario;
            path_len(r) = m.total_path_length;
            comp_ms(r)  = 1e3 * m.mean_compute_time;
            t_goal(r)   = m.max_time_to_goal;
            if ~isfinite(t_goal(r)), t_goal(r) = m.sim_time; end
        end

        subplot(1, 3, 1);
        bar(path_len); set(gca, 'XTickLabel', labels); xtickangle(30);
        ylabel('Total path length [m]'); title('Path length'); grid on;

        subplot(1, 3, 2);
        bar(t_goal); set(gca, 'XTickLabel', labels); xtickangle(30);
        ylabel('Time to goal [s]'); title('Max time to goal'); grid on;

        subplot(1, 3, 3);
        bar(comp_ms); set(gca, 'XTickLabel', labels); xtickangle(30);
        ylabel('Mean compute time [ms]'); title('Compute time'); grid on;
    end
end

function draw_circle(xc, yc, r, color)
    th = linspace(0, 2*pi, 48);
    fill(xc + r * cos(th), yc + r * sin(th), color, ...
         'FaceAlpha', 0.35, 'EdgeColor', color, 'HandleVisibility', 'off');
end
