function U_nom = nominal_controller(X, goals, params)
    e     = goals - X(:, 1:2);
    alpha = atan2(e(:, 2), e(:, 1)) - X(:, 3);
    alpha = atan2(sin(alpha), cos(alpha));
    U_nom = [params.k_v * vecnorm(e, 2, 2) .* max(cos(alpha), 0), params.k_omega * alpha];
end
