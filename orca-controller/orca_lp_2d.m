function v_new = orca_lp_2d(v_pref, normals, offsets, v_max)
% ORCA_LP_2D  Closest feasible velocity to v_pref under ORCA half-planes.
%
%   v_new = orca_lp_2d(v_pref, normals, offsets, v_max)
%
%   Geometric 2D LP (RVO2-style):
%       minimize  ||v - v_pref||
%       s.t.      normals(k,:) · v >= offsets(k)
%                 ||v|| <= v_max
%
%   On joint infeasibility, returns the velocity that minimizes the
%   worst half-plane violation (linearProgram3 fallback).

    v_pref = v_pref(:).';
    if nargin < 2 || isempty(normals)
        v_new = clamp_speed(v_pref, v_max);
        return;
    end

    % Convert half-planes to RVO2 lines: point + direction, feasible on the left
    L = size(normals, 1);
    points = zeros(L, 2);
    dirs   = zeros(L, 2);
    for i = 1:L
        n = normals(i, :);
        points(i, :) = offsets(i) * n;
        dirs(i, :)   = [n(2), -n(1)];   % so left normal of dir equals n
    end

    [fail, v_new] = linear_program2(points, dirs, v_max, v_pref, false);
    if fail >= 0
        % Continue from LP2's partial result (satisfies lines 1..fail-1)
        v_new = linear_program3(points, dirs, v_max, fail, v_new);
    end
end

function [fail, result] = linear_program2(points, dirs, v_max, opt_vel, direction_opt)
% Returns fail = -1 on success, else index of the first infeasible line.
% direction_opt: if true, maximize dirs(end)·v (used by LP3); else closest to opt_vel.

    result = clamp_speed(opt_vel, v_max);
    fail = -1;
    L = size(points, 1);

    for i = 1:L
        if det2(dirs(i, :), result - points(i, :)) >= -1e-9
            continue;
        end

        temp_result = result;
        [ok, result] = linear_program1(points, dirs, i, v_max, opt_vel, direction_opt);
        if ~ok
            result = temp_result;  % keep the last feasible result (RVO2)
            fail = i;
            return;
        end
    end
end

function [ok, result] = linear_program1(points, dirs, line_no, v_max, opt_vel, direction_opt)
% Optimize on lines(line_no) subject to lines 1..line_no-1 and ||v||<=v_max.

    point = points(line_no, :);
    dir   = dirs(line_no, :);

    t_left  = -inf;
    t_right =  inf;

    for i = 1:line_no-1
        denominator = det2(dir, dirs(i, :));
        numerator   = det2(dirs(i, :), point - points(i, :));

        if abs(denominator) <= 1e-8
            % Parallel
            if numerator < 0
                ok = false;
                result = [0, 0];
                return;
            end
            continue;
        end

        t = numerator / denominator;
        if denominator >= 0
            t_right = min(t_right, t);  % right bound
        else
            t_left = max(t_left, t);    % left bound
        end

        if t_left > t_right
            ok = false;
            result = [0, 0];
            return;
        end
    end

    % Intersect with speed disc via quadratic on the line
    % ||point + t*dir||^2 <= v_max^2, ||dir|| = 1
    a = 1;  % dir·dir
    b = 2 * (point * dir.');
    c = (point * point.') - v_max * v_max;
    discriminant = b * b - 4 * a * c;

    if discriminant < 0
        ok = false;
        result = [0, 0];
        return;
    end

    sqrt_disc = sqrt(discriminant);
    t_disc_left  = (-b - sqrt_disc) / 2;
    t_disc_right = (-b + sqrt_disc) / 2;
    t_left  = max(t_left,  t_disc_left);
    t_right = min(t_right, t_disc_right);

    if t_left > t_right
        ok = false;
        result = [0, 0];
        return;
    end

    if direction_opt
        % Maximize dir · v = dir·point + t  (since ||dir||=1); pick larger t
        if dir * opt_vel.' > 0
            t = t_right;
        else
            t = t_left;
        end
    else
        t = (opt_vel - point) * dir.';
        t = min(max(t, t_left), t_right);
    end

    result = point + t * dir;
    ok = true;
end

function result = linear_program3(points, dirs, v_max, fail_index, result)
% Minimize penetration depth beginning at the first failing line.
% result: LP2's partial solution, which satisfies lines 1..fail_index-1.

    distance = 0;
    L = size(points, 1);

    for i = fail_index:L
        if det2(dirs(i, :), result - points(i, :)) >= distance
            continue;
        end

        % Project lines 1..i-1 onto the "penalty" space of line i
        proj_points = zeros(i - 1, 2);
        proj_dirs   = zeros(i - 1, 2);
        count = 0;

        for j = 1:i-1
            determinant = det2(dirs(i, :), dirs(j, :));

            if abs(determinant) <= 1e-8
                if dirs(i, :) * dirs(j, :).' > 0
                    continue;  % same direction
                end
                % Opposite directions: average the points; direction is
                % normalize(dir_j - dir_i) = dir_j, as in RVO2
                count = count + 1;
                proj_points(count, :) = 0.5 * (points(i, :) + points(j, :));
                proj_dirs(count, :)   = normalize_row(dirs(j, :) - dirs(i, :));
                continue;
            end

            count = count + 1;
            proj_points(count, :) = points(i, :) + ...
                (det2(dirs(j, :), points(i, :) - points(j, :)) / determinant) * dirs(i, :);
            proj_dirs(count, :) = normalize_row(dirs(j, :) - dirs(i, :));
        end

        proj_points = proj_points(1:count, :);
        proj_dirs   = proj_dirs(1:count, :);

        % Optimize in direction of the failing line's left normal (into feasible side)
        opt_vel = [-dirs(i, 2), dirs(i, 1)];  % left unit normal of dirs(i)
        opt_vel = v_max * opt_vel;

        [fail, new_result] = linear_program2(proj_points, proj_dirs, v_max, opt_vel, true);
        if fail < 0
            result = new_result;
            distance = det2(dirs(i, :), result - points(i, :));
        end
    end
end

function v = clamp_speed(v, v_max)
    s = norm(v);
    if s > v_max && s > 0
        v = (v_max / s) * v;
    end
end

function d = det2(a, b)
    d = a(1) * b(2) - a(2) * b(1);
end

function r = normalize_row(v)
    n = norm(v);
    if n < 1e-12
        r = [1, 0];
    else
        r = v / n;
    end
end
