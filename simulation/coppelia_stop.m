function coppelia_stop(sim)
% Stops the CoppeliaSim simulation (if running) and waits until it has stopped.
    if sim.getSimulationState() ~= sim.simulation_stopped
        sim.stopSimulation();
        t0 = tic;
        while sim.getSimulationState() ~= sim.simulation_stopped && toc(t0) < 5
            pause(0.05);
        end
    end
end
