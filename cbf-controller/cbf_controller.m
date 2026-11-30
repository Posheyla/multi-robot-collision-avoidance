function U = cbf_controller(X, U_nom, U_prev, params) %#ok<INUSL>
% CBF-QP collision avoidance. PLACEHOLDER: passes U_nom through.
% X: N x 3 [x y theta], U_nom/U_prev/U: N x 2 [v omega].
% Static obstacles: params.obstacles (M x 3 [x y r]).
    U = U_nom;
end
