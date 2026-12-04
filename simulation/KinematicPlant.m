classdef KinematicPlant < handle
% Ideal unicycle plant: integrates robot_model in MATLAB (no physics).
% Plants implement X = reset(scn), X = step(U), close().
    properties
        params
        X
    end

    methods
        function obj = KinematicPlant(params)
            obj.params = params;
        end

        function X = reset(obj, scn)
            obj.X = scn.X0;
            X = obj.X;
        end

        function X = step(obj, U)
            obj.X = robot_model(obj.X, U, obj.params);
            X = obj.X;
        end

        function close(~)
        end
    end
end
