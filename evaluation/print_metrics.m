function print_metrics(metrics)
% PRINT_METRICS  Concise console summary of compute_metrics output.

    if nargin < 1 || isempty(metrics)
        fprintf('No metrics to print.\n');
        return;
    end

    fprintf('\n=== %s | %s (N=%d) ===\n', metrics.method, metrics.scenario, metrics.N);
    fprintf('  Completed:          %s  (rate %.0f%%)\n', ...
            string(metrics.completed), 100 * metrics.completion_rate);
    fprintf('  Min robot distance: %.3f m  (d_safe = %.2f m)%s\n', ...
            metrics.min_robot_distance, metrics.d_safe, ...
            ternary(metrics.safety_violation, '  [VIOLATION]', ''));
    if isfinite(metrics.min_obstacle_distance)
        fprintf('  Min obstacle dist:  %.3f m (surface clearance)\n', ...
                metrics.min_obstacle_distance);
    end
    fprintf('  Time to goal:       mean %.2f s, max %s s\n', ...
            metrics.mean_time_to_goal, fmt_inf(metrics.max_time_to_goal));
    fprintf('  Path length:        total %.2f m\n', metrics.total_path_length);
    fprintf('  Compute time:       mean %.3f ms, max %.3f ms\n', ...
            1e3 * metrics.mean_compute_time, 1e3 * metrics.max_compute_time);
    fprintf('  Sim duration:       %.2f s\n', metrics.sim_time);
end

function s = ternary(cond, a, b)
    if cond, s = a; else, s = b; end
end

function s = fmt_inf(x)
    if isfinite(x), s = sprintf('%.2f', x); else, s = 'Inf'; end
end
