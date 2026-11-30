function replay_history(history, viewer, speed)
    if nargin < 3, speed = 1.0; end

    cleaner = onCleanup(@() viewer.close()); %#ok<NASGU>
    viewer.init(history.scenario);
    for k = 1:size(history.X, 3)
        t0 = tic;
        viewer.update(history.X(:, :, k), history.t(k));
        pause(max(0, history.params.dt / speed - toc(t0)));
    end
end
