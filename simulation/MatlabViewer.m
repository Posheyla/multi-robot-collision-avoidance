classdef MatlabViewer < handle
    properties
        params
        fig
        ax
        bodies
        headings
        trails
        circle
    end

    methods
        function obj = MatlabViewer(params)
            obj.params = params;
        end

        function init(obj, scn)
            N    = size(scn.X0, 1);
            cols = lines(N);
            th   = linspace(0, 2*pi, 24)';
            obj.circle = obj.params.robot_radius * [cos(th) sin(th)];

            obj.fig = figure('Name', "Live: " + scn.name);
            try theme(obj.fig, 'light'); catch, end
            obj.ax = axes(obj.fig);
            hold(obj.ax, 'on'); grid(obj.ax, 'on'); axis(obj.ax, 'equal');
            axis(obj.ax, scn.bounds);

            for o = scn.obstacles'
                rectangle(obj.ax, 'Position', [o(1)-o(3) o(2)-o(3) 2*o(3) 2*o(3)], ...
                          'Curvature', [1 1], 'FaceColor', [0.6 0.6 0.6], 'EdgeColor', 'none');
            end

            obj.bodies   = gobjects(N, 1);
            obj.headings = gobjects(N, 1);
            obj.trails   = gobjects(N, 1);
            for i = 1:N
                plot(obj.ax, scn.goals(i, 1), scn.goals(i, 2), 'x', ...
                     'Color', cols(i, :), 'MarkerSize', 10, 'LineWidth', 2);
                obj.trails(i)   = animatedline(obj.ax, 'Color', cols(i, :));
                obj.bodies(i)   = patch(obj.ax, nan, nan, cols(i, :), ...
                                        'FaceAlpha', 0.4, 'EdgeColor', cols(i, :));
                obj.headings(i) = plot(obj.ax, nan, nan, 'k-', 'LineWidth', 1.5);
            end
        end

        function update(obj, X, t)
            if ~isvalid(obj.fig), return; end
            r = obj.params.robot_radius;
            for i = 1:size(X, 1)
                addpoints(obj.trails(i), X(i, 1), X(i, 2));
                set(obj.bodies(i), 'XData', X(i, 1) + obj.circle(:, 1), ...
                                   'YData', X(i, 2) + obj.circle(:, 2));
                set(obj.headings(i), 'XData', X(i, 1) + [0 r*cos(X(i, 3))], ...
                                     'YData', X(i, 2) + [0 r*sin(X(i, 3))]);
            end
            title(obj.ax, sprintf('t = %.2f s', t));
            drawnow limitrate;
        end

        function close(~)
        end
    end
end
