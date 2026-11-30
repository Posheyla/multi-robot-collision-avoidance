function U = saturate_controls(U, params)
    U(:, 1) = min(max(U(:, 1), params.v_min), params.v_max);
    U(:, 2) = min(max(U(:, 2), -params.omega_max), params.omega_max);
end
