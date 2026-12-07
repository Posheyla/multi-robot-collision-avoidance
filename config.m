function params = config()
    params.dt = 0.05;            % [s]
    params.T_max = 60;           % [s]
    params.seed = 42;
    
    %Differential-drive robot
    params.robot_radius = 0.15;  % [m]
    params.wheel_radius = 0.05;  % [m]
    params.wheel_base = 0.25;    % [m]

    %Actuator constraints
    params.v_max = 0.5;          % [m/s]
    params.v_min = 0.0;          % [m/s]
    params.omega_max = 1.5;      % [rad/s]

    %Common safety requirements
    params.safety_margin = 0.10; % [m]
    params.obstacle_safety_margin = ...
        params.safety_margin;

    params.d_safe = ...
        2 * params.robot_radius + params.safety_margin;
    params.neighbor_range = 3.0; % [m]

    %Navigation parameters
    params.goal_tolerance = 0.10; % [m]
    params.waypoint_tolerance = 0.25; % [m] distance at which a waypoint counts as reached

    params.k_v = 0.8;
    params.k_omega = 2.0;

    %Experimental configuration
    params.comparison_mode = "matched"; % % "original": reproduce previous controller settings; "matched" : use common physical safety requirements
    
    %CBF parameters
    params.cbf.gamma = 2.0;
    params.cbf.lookahead = 0.05;
    params.cbf.weight_v = 1.0;
    params.cbf.weight_omega = 0.05;
    params.cbf.feas_tol = 1e-7;

    params.cbf.bias_omega = 2.0;   % [rad/s] right-hand-rule turn bias (0 = off)
    params.cbf.bias_range = 2.5;   % [m] neighbours closer than this bias the turn

    % ORCA parameters
    params.orca.time_horizon = 3.0;
    params.orca.right_bias = 0.15;   % [m/s] symmetry-breaking preferred-velocity bias

    switch params.comparison_mode

        case "original"

            % Preserve original ORCA configuration
            params.orca.robot_buffer = 0.01;
            params.orca.obstacle_margin = 0.02;

        case "matched"

            % Common physical safety requirements
            params.orca.robot_buffer = 0.0;

            params.orca.obstacle_margin = ...
                params.obstacle_safety_margin;

        otherwise

            error('Unknown comparison mode.');

    end

    %CoppeliaSim
    params.coppelia.client_path = "";  % optional, auto-detected if empty

    params.coppelia.realtime       = true;  % pace each step to dt of wall-clock time
    params.coppelia.robot_mass     = 2.0;   % [kg] chassis + casters
    params.coppelia.wheel_mass     = 0.1;   % [kg] per wheel
    params.coppelia.wheel_torque   = 0.5;   % [N m] motor torque limit per wheel
    params.coppelia.wheel_friction = 1.0;   % wheel-floor friction coefficient

    %Derived simulation parameters
    params.max_steps = ceil(params.T_max / params.dt);
    
end
