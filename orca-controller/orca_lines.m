function [normals, offsets] = orca_lines(p_i, v_i, neighbors, obstacles, params)
% ORCA_LINES  Half-plane constraints for one agent (ORCA / RVO2).
%
%   [normals, offsets] = orca_lines(p_i, v_i, neighbors, obstacles, params)
%
%   Each row defines a feasible half-plane:
%       normals(k,:) · v  >=  offsets(k)
%
%   Inputs:
%       p_i        - 1 x 2 position of agent i
%       v_i        - 1 x 2 current velocity of agent i
%       neighbors  - struct array with fields p (1x2), v (1x2), radius (scalar)
%                    (radius is the *combined* radius r_i + r_j)
%       obstacles  - M x 3 [x y r] static discs, or empty
%       params     - config (orca.time_horizon, robot_radius, safety_margin, dt)
%
%   Outputs:
%       normals - L x 2 unit normals into the feasible half-plane
%       offsets - L x 1 plane offsets

    tau = params.orca.time_horizon;
    dt  = params.dt;

    lines_n = zeros(0, 2);
    lines_o = zeros(0, 1);

    % Neighbor robots: reciprocal responsibility 1/2
    for j = 1:numel(neighbors)
        [n, o] = pair_line(p_i, v_i, neighbors(j).p, neighbors(j).v, ...
                           neighbors(j).radius, tau, dt, 0.5);
        lines_n(end+1, :) = n; %#ok<AGROW>
        lines_o(end+1, 1) = o; %#ok<AGROW>
    end

    
    % Static obstacles: full responsibility on the robot.
    % Use the obstacle safety margin defined in config.m.

    if ~isempty(obstacles)

        for m = 1:size(obstacles, 1)

            r_comb = params.robot_radius ...
                   + obstacles(m, 3) ...
                   + params.orca.obstacle_margin;

            [n, o] = pair_line( ...
                p_i, ...
                v_i, ...
                obstacles(m, 1:2), ...
                [0 0], ...
                r_comb, ...
                tau, ...
                dt, ...
                1.0);

            lines_n(end+1, :) = n;
            lines_o(end+1, 1) = o;

        end

    end
    normals = lines_n;
    offsets = lines_o;
end

function [n, offset] = pair_line(p_i, v_i, p_j, v_j, r_comb, tau, dt, responsibility)
% One ORCA half-plane. responsibility = 0.5 (agent) or 1.0 (obstacle).

    rel_pos = p_j - p_i;
    rel_vel = v_i - v_j;
    dist_sq = rel_pos * rel_pos.';
    r_sq = r_comb * r_comb;
    inv_tau = 1 / tau;

    if dist_sq > r_sq
        % No collision: truncated velocity obstacle
        w = rel_vel - inv_tau * rel_pos;
        w_len_sq = w * w.';
        dot_wp = w * rel_pos.';

        if dot_wp < 0 && (dot_wp * dot_wp) > r_sq * w_len_sq
            % Project onto cutoff circle
            w_len = sqrt(max(w_len_sq, 0));
            unit_w = w / max(w_len, 1e-12);
            direction = [unit_w(2), -unit_w(1)];
            u = (r_comb * inv_tau - w_len) * unit_w;
        else
            % Project onto VO legs
            leg = sqrt(max(dist_sq - r_sq, 0));
            if det2(rel_pos, w) > 0
                direction = [rel_pos(1) * leg - rel_pos(2) * r_comb, ...
                             rel_pos(1) * r_comb + rel_pos(2) * leg] / dist_sq;
            else
                direction = -[rel_pos(1) * leg + rel_pos(2) * r_comb, ...
                             -rel_pos(1) * r_comb + rel_pos(2) * leg] / dist_sq;
            end
            d_len = norm(direction);
            if d_len > 1e-12
                direction = direction / d_len;
            end
            u = (rel_vel * direction.') * direction - rel_vel;
        end
    else
        % Already colliding: use simulation timestep cutoff
        inv_dt = 1 / max(dt, 1e-6);
        w = rel_vel - inv_dt * rel_pos;
        w_len = norm(w);
        if w_len < 1e-12
            dist = sqrt(max(dist_sq, 1e-12));
            unit_w = rel_pos / dist;
            w_len = 0;
        else
            unit_w = w / w_len;
        end
        direction = [unit_w(2), -unit_w(1)];
        u = (r_comb * inv_dt - w_len) * unit_w;
    end

    point = v_i + responsibility * u;

    % Feasible side is left of directed boundary line (RVO2)
    n = [-direction(2), direction(1)];
    n_len = norm(n);
    if n_len < 1e-12
        n = [1, 0];
    else
        n = n / n_len;
    end
    offset = n * point.';
end

function d = det2(a, b)
    d = a(1) * b(2) - a(2) * b(1);
end
