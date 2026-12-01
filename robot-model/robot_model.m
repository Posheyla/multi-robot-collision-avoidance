function X_next = robot_model(X, U, params)
    X_next = X + params.dt * [U(:, 1) .* cos(X(:, 3)), U(:, 1) .* sin(X(:, 3)), U(:, 2)];
end
