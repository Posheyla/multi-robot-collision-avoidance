classdef CoppeliaPlant < handle
% Physics-in-the-loop plant: dynamic differential-drive robots in CoppeliaSim
% (4.6+, ZMQ Remote API). step(U) converts [v, omega] to wheel speeds with
% body_to_wheel, drives velocity-controlled wheel motors for one simulation
% step of params.dt and returns the poses measured by the physics engine.
%
% Each robot is a chassis (radius robot_radius) carried by two motorised
% wheels (wheel_radius, wheel_base apart) and two frictionless casters.
% Robots, obstacles and the floor are respondable, so contacts are real.
% Everything is created on reset and removed on close.
    properties
        params
        client
        sim
        world
        floor_z  = 0      % top of the floor we create
        scene_floor = struct('h', {}, 'respondable', {}, 'layer', {})  % saved to restore on close
        base     = []     % N x 1 chassis compound shapes
        ref      = []     % N x 1 dummies at the axle centre, used to read the pose
        motors   = []     % N x 2 [right, left] wheel joints
        trails   = []
        created  = []
        t_wall            % tic of the previous step, for real-time pacing
        overruns = 0      % steps where the loop took longer than dt
    end

    methods
        function obj = CoppeliaPlant(params)
            obj.params = params;
            [obj.client, obj.sim] = coppelia_connect(params);
            obj.world = obj.sim.handle_world;
        end

        function X = reset(obj, scn)
            sim = obj.sim;
            obj.close();
            obj.setTimeStep(obj.params.dt);

            N    = size(scn.X0, 1);
            cols = lines(N);
            z0   = obj.floor_z;

            % The default scene floor is only 5 x 5 m, so robots starting near its
            % edge fall off. Replace it for the run with one sized to the scenario
            % (two stacked floors would give the wheels two contact surfaces).
            obj.suspendSceneFloor();
            b = scn.bounds + [-1 1 -1 1];
            % Same thickness and friction as the default floor.
            fl = obj.makeShape(sim.primitiveshape_cuboid, [b(2)-b(1) b(4)-b(3) 0.2], ...
                               [mean(b(1:2)) mean(b(3:4)) z0-0.1], [0.85 0.85 0.85], 24);
            obj.setFriction(fl, 1.0);

            obj.base   = zeros(N, 1);
            obj.ref    = zeros(N, 1);
            obj.motors = zeros(N, 2);
            obj.trails = zeros(N, 1);
            for i = 1:N
                obj.buildRobot(i, scn.X0(i, :), cols(i, :));
                obj.makeShape(sim.primitiveshape_cylinder, [0.2 0.2 0.004], ...
                              [scn.goals(i, :) z0+0.002], cols(i, :), 16);
                obj.trails(i) = sim.addDrawingObject(sim.drawing_linestrip, 2, 0, -1, 100000, cols(i, :));
            end

            for o = scn.obstacles'
                % options 24 = static, respondable
                obj.makeShape(sim.primitiveshape_cylinder, [2*o(3) 2*o(3) 0.3], ...
                              [o(1) o(2) z0+0.15], [0.5 0.5 0.5], 24);
            end

            obj.client.setStepping(true);
            sim.startSimulation();
            X = obj.readPoses();
            obj.overruns = 0;
            obj.t_wall   = tic;
        end

        function X = step(obj, U)
            sim = obj.sim;
            W = body_to_wheel(U, obj.params);   % [omega_R, omega_L]
            for i = 1:numel(obj.base)
                sim.setJointTargetVelocity(obj.motors(i, 1), W(i, 1));
                sim.setJointTargetVelocity(obj.motors(i, 2), W(i, 2));
            end
            obj.client.step();

            X = obj.readPoses();
            for i = 1:numel(obj.base)
                sim.addDrawingObjectItem(obj.trails(i), [X(i, 1:2) obj.floor_z + 0.005]);
            end

            if obj.params.coppelia.realtime
                lag = obj.params.dt - toc(obj.t_wall);
                if lag > 0, pause(lag); else, obj.overruns = obj.overruns + 1; end
                obj.t_wall = tic;
            end
        end

        function close(obj)
            sim = obj.sim;
            try obj.client.setStepping(false); catch, end
            coppelia_stop(sim);
            for d = obj.trails(:)'
                try sim.removeDrawingObject(d); catch, end
            end
            if ~isempty(obj.created)
                try
                    sim.removeObjects(num2cell(int64(obj.created)));
                catch
                    for h = obj.created
                        try sim.removeObjects({int64(h)}); catch, end
                    end
                end
            end
            obj.restoreSceneFloor();
            obj.created = [];
            obj.base    = [];
            obj.ref     = [];
            obj.motors  = [];
            obj.trails  = [];
        end
    end

    methods (Access = private)
        function buildRobot(obj, i, x0, rgb)
            % Built at the origin facing +x, then moved to x0 as a whole.
            sim = obj.sim;
            cp  = obj.params.coppelia;
            r   = obj.params.robot_radius;
            rw  = obj.params.wheel_radius;
            L   = obj.params.wheel_base;
            z0  = obj.floor_z;

            % Chassis sits above the wheels so chassis and wheel geometry never
            % overlap (they would otherwise collide with each other).
            hc = 0.06;
            zc = z0 + 2*rw + 0.005 + hc/2;
            zb = zc - hc/2;                 % chassis underside
            rc = rw / 2;                    % caster radius
            gc = 0.003;                     % caster clearance: the weight must rest on
                                            % the wheels, or they have no traction
            xc = 0.6 * r;                   % caster offset (front and back)

            % options 8 = dynamic, respondable
            parts = obj.newShape(sim.primitiveshape_cylinder, [2*r 2*r hc], [0 0 zc], rgb, 8);
            for sx = [1 -1]
                parts(end+1) = obj.newShape(sim.primitiveshape_spheroid, [2*rc 2*rc 2*rc], ...
                                            [sx*xc 0 z0+gc+rc], [0.2 0.2 0.2], 8); %#ok<AGROW>
                parts(end+1) = obj.newShape(sim.primitiveshape_cylinder, [0.01 0.01 zb-z0-gc-rc], ...
                                            [sx*xc 0 (zb+z0+gc+rc)/2], [0.2 0.2 0.2], 8); %#ok<AGROW>
            end
            base = sim.groupShapes(num2cell(int64(parts)));
            obj.created(end + 1) = base;
            sim.setObjectAlias(base, sprintf('robot%d', i - 1));
            obj.setDynamics(base, 8);       % grouping drops the dynamic/respondable flags
            sim.computeMassAndInertia(base, cp.robot_mass / (pi * r^2 * hc));
            obj.setFriction(base, 0);       % casters slide freely
            % Make the robot a model so its own parts use the local respondable
            % mask (low byte): chassis 0x01, wheels 0x02, so they never touch
            % each other. Other robots and the scene use the global byte (0xFF).
            sim.setModelProperty(base, 0);
            sim.setObjectInt32Param(base, sim.shapeintparam_respondable_mask, hex2dec('FF01'));

            marker = obj.makeShape(sim.primitiveshape_cuboid, [r 0.04 0.02], ...
                                   [r/2 0 zc+hc/2+0.01], [0 0 0], 16);
            sim.setObjectParent(marker, base, true);

            % Wheel joints: z-axis along +y, so positive velocity drives forward.
            ys   = [-L/2, L/2];             % [right, left], matching body_to_wheel
            side = {'right', 'left'};
            ww = 0.02;
            for k = 1:2
                try
                    mode = sim.jointmode_dynamic;
                catch
                    mode = sim.jointmode_force;
                end
                j = sim.createJoint(sim.joint_revolute_subtype, mode, 0, [0.04 0.01]);
                obj.created(end + 1) = j;
                sim.setObjectAlias(j, sprintf('%s_motor', side{k}));
                sim.setObjectPosition(j, [0 ys(k) z0+rw], obj.world);
                sim.setObjectOrientation(j, [-pi/2 0 0], obj.world);
                try sim.setObjectInt32Param(j, sim.jointintparam_motor_enabled, 1); catch, end
                try sim.setObjectInt32Param(j, sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity); catch, end
                try
                    sim.setJointTargetForce(j, cp.wheel_torque);
                catch
                    sim.setJointMaxForce(j, cp.wheel_torque);
                end
                sim.setJointTargetVelocity(j, 0);

                wheel = obj.newShape(sim.primitiveshape_cylinder, [2*rw 2*rw ww], ...
                                     [0 ys(k) z0+rw], [0.1 0.1 0.1], 8);
                obj.created(end + 1) = wheel;
                sim.setObjectOrientation(wheel, [-pi/2 0 0], obj.world);
                sim.computeMassAndInertia(wheel, cp.wheel_mass / (pi * rw^2 * ww));
                obj.setFriction(wheel, cp.wheel_friction);
                sim.setObjectInt32Param(wheel, sim.shapeintparam_respondable_mask, hex2dec('FF02'));

                sim.setObjectParent(wheel, j, true);
                sim.setObjectParent(j, base, true);
                obj.motors(i, k) = j;
            end

            % Pose reference at the axle centre, aligned with the robot heading.
            ref = sim.createDummy(0.02);
            obj.created(end + 1) = ref;
            sim.setObjectPosition(ref, [0 0 z0+rw], obj.world);
            sim.setObjectParent(ref, base, true);

            % Move the finished robot to its start pose via a temporary root.
            root = sim.createDummy(0.01);
            sim.setObjectParent(base, root, true);
            sim.setObjectPosition(root, [x0(1) x0(2) 0], obj.world);
            sim.setObjectOrientation(root, [0 0 x0(3)], obj.world);
            sim.setObjectParent(base, -1, true);
            sim.removeObjects({int64(root)});

            obj.base(i) = base;
            obj.ref(i)  = ref;
        end

        function X = readPoses(obj)
            N = numel(obj.ref);
            X = zeros(N, 3);
            for i = 1:N
                m = CoppeliaPlant.toVec(obj.sim.getObjectMatrix(obj.ref(i), obj.world));
                % m = [Xx Yx Zx px  Xy Yy Zy py  Xz Yz Zz pz]
                X(i, :) = [m(4), m(8), atan2(m(5), m(1))];
            end
        end

        function suspendSceneFloor(obj)
            % Hide the scene's /Floor and make it non-respondable until close.
            sim = obj.sim;
            try
                root = sim.getObject('/Floor');
            catch
                return;   % scene has no default floor
            end
            hs = [root, CoppeliaPlant.toVec(sim.getObjectsInTree(root, sim.object_shape_type, 1))];
            for h = hs
                saved.h           = h;
                saved.respondable = sim.getObjectInt32Param(h, sim.shapeintparam_respondable);
                saved.layer       = sim.getObjectInt32Param(h, sim.objintparam_visibility_layer);
                obj.scene_floor(end + 1) = saved;
                sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0);
                sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 0);
            end
        end

        function restoreSceneFloor(obj)
            for f = obj.scene_floor
                try
                    obj.sim.setObjectInt32Param(f.h, obj.sim.shapeintparam_respondable, f.respondable);
                    obj.sim.setObjectInt32Param(f.h, obj.sim.objintparam_visibility_layer, f.layer);
                catch
                end
            end
            obj.scene_floor = obj.scene_floor([]);
        end

        function setTimeStep(obj, dt)
            sim = obj.sim;
            try sim.setFloatParam(sim.floatparam_simulation_time_step, dt); catch, end
            actual = sim.getSimulationTimeStep();
            if abs(actual - dt) > 1e-6
                warning('CoppeliaSim time step is %.4g s but params.dt is %.4g s; set it in the simulation settings.', ...
                        actual, dt);
            end
        end

        function setFriction(obj, h, mu)
            % Set for every engine that may be selected; unknown ones are skipped.
            sim = obj.sim;
            try sim.setEngineFloatParam(sim.bullet_body_friction,        h, mu); catch, end
            try sim.setEngineFloatParam(sim.ode_body_friction,           h, mu); catch, end
            try sim.setEngineFloatParam(sim.newton_body_staticfriction,  h, mu); catch, end
            try sim.setEngineFloatParam(sim.newton_body_kineticfriction, h, mu); catch, end
            try sim.setEngineFloatParam(sim.mujoco_body_friction1,       h, mu); catch, end
        end

        function setDynamics(obj, h, options)
            % Apply option bits 8 (respondable) and 16 (static) explicitly; not
            % every CoppeliaSim version honours them in createPrimitiveShape.
            sim = obj.sim;
            sim.setObjectInt32Param(h, sim.shapeintparam_static,      double(bitand(options, 16) > 0));
            sim.setObjectInt32Param(h, sim.shapeintparam_respondable, double(bitand(options, 8) > 0));
        end

        function hdl = newShape(obj, type, sizes, pos, rgb, options)
            % Shape that is not tracked in obj.created (e.g. it is grouped later).
            sim = obj.sim;
            hdl = sim.createPrimitiveShape(type, sizes, options);
            obj.setDynamics(hdl, options);
            sim.setObjectPosition(hdl, pos, obj.world);
            sim.setObjectColor(hdl, 0, sim.colorcomponent_ambient_diffuse, rgb);
        end

        function hdl = makeShape(obj, type, sizes, pos, rgb, options)
            hdl = obj.newShape(type, sizes, pos, rgb, options);
            obj.created(end + 1) = hdl;
        end
    end

    methods (Static, Access = private)
        function v = toVec(v)
            if iscell(v), v = cell2mat(v); end
            v = double(v(:)');
        end
    end
end
