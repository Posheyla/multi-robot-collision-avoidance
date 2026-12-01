classdef CoppeliaViewer < handle
% Mirrors the MATLAB simulation in CoppeliaSim (4.6+) via the ZMQ Remote API.
% Robots, goals and obstacles are created on init and removed on close.
    properties
        params
        client
        sim
        world
        bodies  = []
        created = []
        trails  = []
        z       = 0.05
    end

    methods
        function obj = CoppeliaViewer(params)
            obj.params = params;
            CoppeliaViewer.addClientPath(params.coppelia.client_path);

            % The ZMQ client blocks forever if nothing is listening, so check first.
            try
                s = java.net.Socket();
                s.connect(java.net.InetSocketAddress('localhost', 23000), 1000);
                s.close();
            catch
                error('CoppeliaSim is not running (nothing on port 23000). Start it first.');
            end

            % The client downloads jeromq.jar into the current folder; keep it out of the repo.
            cache = fullfile(prefdir, 'coppelia_zmq');
            if ~isfolder(cache), mkdir(cache); end
            old = cd(cache);
            obj.client = RemoteAPIClient();
            cd(old);

            obj.sim   = obj.client.require('sim');
            obj.world = obj.sim.handle_world;
        end

        function init(obj, scn)
            sim = obj.sim;
            obj.stopIfRunning();

            N    = size(scn.X0, 1);
            cols = lines(N);
            r    = obj.params.robot_radius;
            h    = 2 * obj.z;

            obj.bodies = zeros(N, 1);
            obj.trails = zeros(N, 1);
            for i = 1:N
                body = obj.makeCylinder(2*r, h, [scn.X0(i, 1:2) obj.z], cols(i, :));
                sim.setObjectAlias(body, sprintf('robot%d', i - 1));
                marker = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [r 0.04 0.02], 16);
                obj.created(end + 1) = marker;
                sim.setObjectColor(marker, 0, sim.colorcomponent_ambient_diffuse, [0 0 0]);
                sim.setObjectParent(marker, body, true);
                sim.setObjectPosition(marker, [r/2 0 h/2 + 0.01], body);
                sim.setObjectOrientation(body, [0 0 scn.X0(i, 3)], obj.world);
                obj.bodies(i) = body;

                obj.makeCylinder(0.2, 0.004, [scn.goals(i, :) 0.002], cols(i, :));
                obj.trails(i) = sim.addDrawingObject(sim.drawing_linestrip, 2, 0, -1, 100000, cols(i, :));
            end

            for o = scn.obstacles'
                obj.makeCylinder(2*o(3), 0.3, [o(1) o(2) 0.15], [0.5 0.5 0.5]);
            end

            obj.client.setStepping(true);
            sim.startSimulation();
        end

        function update(obj, X, ~)
            for i = 1:size(X, 1)
                obj.sim.setObjectPosition(obj.bodies(i), [X(i, 1:2) obj.z], obj.world);
                obj.sim.setObjectOrientation(obj.bodies(i), [0 0 X(i, 3)], obj.world);
                obj.sim.addDrawingObjectItem(obj.trails(i), [X(i, 1:2) 0.005]);
            end
            obj.client.step();
        end

        function close(obj)
            try obj.client.setStepping(false); catch, end
            obj.stopIfRunning();
            for d = obj.trails(:)'
                try obj.sim.removeDrawingObject(d); catch, end
            end
            % cell array so a single handle is still sent as a list
            if ~isempty(obj.created)
                try obj.sim.removeObjects(num2cell(obj.created)); catch, end
            end
            obj.created = [];
            obj.bodies  = [];
            obj.trails  = [];
        end
    end

    methods (Access = private)
        function hdl = makeCylinder(obj, diameter, height, pos, rgb)
            % options 16 = static, non-respondable
            hdl = obj.sim.createPrimitiveShape(obj.sim.primitiveshape_cylinder, ...
                                               [diameter diameter height], 16);
            obj.created(end + 1) = hdl;
            obj.sim.setObjectPosition(hdl, pos, obj.world);
            obj.sim.setObjectColor(hdl, 0, obj.sim.colorcomponent_ambient_diffuse, rgb);
        end

        function stopIfRunning(obj)
            sim = obj.sim;
            if sim.getSimulationState() ~= sim.simulation_stopped
                sim.stopSimulation();
                t0 = tic;
                while sim.getSimulationState() ~= sim.simulation_stopped && toc(t0) < 5
                    pause(0.05);
                end
            end
        end
    end

    methods (Static, Access = private)
        function addClientPath(client_path)
            if exist('RemoteAPIClient') > 0, return; end %#ok<EXIST>
            sub = fullfile('programming', 'zmqRemoteApi', 'clients', 'matlab');
            cands = [string(client_path), ...
                     fullfile(getenv('COPPELIASIM_ROOT_DIR'), sub), ...
                     fullfile("C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu", sub), ...
                     fullfile("C:\Program Files\CoppeliaRobotics\CoppeliaSim", sub)];
            for c = cands
                if strlength(c) > 0 && isfolder(c)
                    addpath(c);
                    return;
                end
            end
            error('CoppeliaSim MATLAB client not found; set params.coppelia.client_path in config.m.');
        end
    end
end
