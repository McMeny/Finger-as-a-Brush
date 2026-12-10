classdef FabSimBlock < matlab.System
    % FabSimBlock  Simulink block for the fab_sim MuJoCo car (use in a MATLAB System block).
    %
    %   Outputs: x, y (m), theta (rad), v (m/s), t (s), done (1 when the sim finishes)
    %   Inputs : steer (rad), speed (m/s target; the sim's PID tracks it)
    %
    % Each Simulink step it sends the command your controller computed from the
    % previous state, then waits for the next state (lockstep with the sim).
    % Inputs are not direct feedthrough, so wiring outputs -> controller ->
    % inputs makes no algebraic loop.
    %
    % It uses the session the model's InitFcn opened (fab_simulink_init, via
    % FabSim.current); if there is none it connects by itself.

    properties (Nontunable)
        SampleTime = 0.02     % control period (s); run_simulink_controller sets it from the sim
    end

    properties (Access = private)
        Sim                   % FabSim connection
        State                 % latest state from the sim
        Done = false
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.Sim = FabSim.current();
            if isempty(obj.Sim) || ~isvalid(obj.Sim)
                obj.Sim = FabSim();
                obj.Sim.connect();
            end
            [obj.State, obj.Done] = obj.Sim.receive();
        end

        function [x, y, theta, v, t, done] = outputImpl(obj, ~, ~)
            if isempty(obj.State)
                x = 0; y = 0; theta = 0; v = 0; t = 0;
            else
                s = obj.State;
                x = s.x; y = s.y; theta = s.theta; v = s.v; t = s.t;
            end
            done = double(obj.Done);
        end

        function updateImpl(obj, steer, speed)
            if obj.Done, return; end
            obj.Sim.send(obj.State.k, steer, speed);
            [s, d] = obj.Sim.receive();
            if d
                obj.Done = true;
            else
                obj.State = s;
            end
        end

        function releaseImpl(obj)
            obj.Sim = [];
        end

        function [f1, f2] = isInputDirectFeedthroughImpl(~, ~, ~)
            f1 = false; f2 = false;
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.SampleTime);
        end

        function n = getNumInputsImpl(~),  n = 2; end
        function n = getNumOutputsImpl(~), n = 6; end

        function varargout = getOutputSizeImpl(~)
            varargout = repmat({[1 1]}, 1, 6);
        end
        function varargout = getOutputDataTypeImpl(~)
            varargout = repmat({'double'}, 1, 6);
        end
        function varargout = isOutputComplexImpl(~)
            varargout = repmat({false}, 1, 6);
        end
        function varargout = isOutputFixedSizeImpl(~)
            varargout = repmat({true}, 1, 6);
        end

        function varargout = getInputNamesImpl(~)
            varargout = {'steer', 'speed'};
        end
        function varargout = getOutputNamesImpl(~)
            varargout = {'x', 'y', 'theta', 'v', 't', 'done'};
        end
        function icon = getIconImpl(~)
            icon = sprintf('MuJoCo car\n(fab_sim)');
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';   % needed for the UDP link
        end
        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end
