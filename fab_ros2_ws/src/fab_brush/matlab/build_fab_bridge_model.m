function build_fab_bridge_model(modelName)
% BUILD_FAB_BRIDGE_MODEL  Create the example Simulink model fab_bridge_example.slx.
%
%   +-------------+  x,y,theta,v   +-----------------------+  steer, speed
%   | MuJoCo car  | -------------> |  Controller           | -------------+
%   | (FabSimBlock)|               |  (MATLAB Function:    |              |
%   +-------------+ <------------- |   your code goes in)  |              |
%          ^ done -> Stop          +-----------------------+              |
%          +--------------------------------------------------------------+
%
% Open the model and replace the Controller block with your own design
% (any Simulink blocks) as long as it outputs steer (rad) and speed (m/s).
% Logged signals end up in out.logsout after a run.
%
% Press Run in the model: its InitFcn (fab_simulink_init) starts the sim in WSL
% and connects, and its StopFcn (fab_simulink_stop) shows the results.
% Settings come from fab_settings.m. The model reads these workspace variables,
% which the InitFcn sets:
%   fab_path, fab_closed, fab_wheelbase, fab_max_steer, fab_speed, fab_ctrl_dt

if nargin < 1, modelName = 'fab_bridge_example'; end
here = fileparts(mfilename('fullpath'));
if bdIsLoaded(modelName), close_system(modelName, 0); end
new_system(modelName);

% ---- blocks
add_block('simulink/User-Defined Functions/MATLAB System', [modelName '/MuJoCo car'], ...
    'System', 'FabSimBlock', 'Position', [60 80 200 220]);
set_param([modelName '/MuJoCo car'], 'SampleTime', 'fab_ctrl_dt');

add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Controller'], ...
    'Position', [330 80 530 220]);
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [modelName '/Controller']);
chart.Script = strjoin({
    'function [steer, speed] = controller(x, y, theta, v, fab_path, fab_closed, fab_wheelbase, fab_max_steer, fab_speed)'
    '% Empty placeholder: write your controller here (or replace this block).'
    '% Inputs: car state x, y, theta, v; the path and car parameters.'
    '% Outputs: steer (rad, + = left) and speed (target m/s for the sim''s PID).'
    'steer = 0;'
    'speed = fab_speed;'
    }, newline);
for name = {'fab_path', 'fab_closed', 'fab_wheelbase', 'fab_max_steer', 'fab_speed'}
    d = find(chart, '-isa', 'Stateflow.Data', 'Name', name{1});
    d.Scope = 'Parameter';
    d.Tunable = false;
end

add_block('simulink/Sinks/Stop Simulation', [modelName '/Stop'], 'Position', [330 280 360 310]);
add_block('simulink/Sinks/Terminator', [modelName '/t'], 'Position', [260 245 275 260]);

add_block('simulink/Sinks/Scope', [modelName '/Scope'], 'Position', [640 60 680 240], ...
    'NumInputPorts', '3');

% ---- wiring: car -> controller -> car (no algebraic loop: FabSimBlock has
% no direct feedthrough), done -> Stop
for p = 1:4
    add_line(modelName, sprintf('MuJoCo car/%d', p), sprintf('Controller/%d', p), 'autorouting', 'smart');
end
add_line(modelName, 'MuJoCo car/5', 't/1');
add_line(modelName, 'MuJoCo car/6', 'Stop/1', 'autorouting', 'smart');
add_line(modelName, 'Controller/1', 'MuJoCo car/1', 'autorouting', 'smart');
add_line(modelName, 'Controller/2', 'MuJoCo car/2', 'autorouting', 'smart');
add_line(modelName, 'Controller/1', 'Scope/1', 'autorouting', 'smart');
add_line(modelName, 'MuJoCo car/4', 'Scope/2', 'autorouting', 'smart');
add_line(modelName, 'Controller/2', 'Scope/3', 'autorouting', 'smart');

% ---- log the signals (out.logsout) with names
names = {'x', 'y', 'theta', 'v'};
for p = 1:4
    ph = get_param([modelName '/MuJoCo car'], 'PortHandles');
    set_param(ph.Outport(p), 'DataLogging', 'on', 'Name', names{p});
end
ph = get_param([modelName '/Controller'], 'PortHandles');
set_param(ph.Outport(1), 'DataLogging', 'on', 'Name', 'steer');
set_param(ph.Outport(2), 'DataLogging', 'on', 'Name', 'speed_cmd');

% ---- solver: fixed-step, discrete, one step per control tick, run until the sim stops
set_param(modelName, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'fab_ctrl_dt', 'StopTime', 'inf', 'SignalLogging', 'on', ...
    'ReturnWorkspaceOutputs', 'on');

% ---- Run starts the sim and connects; Stop / finish shows the results
set_param(modelName, 'InitFcn', 'fab_simulink_init(bdroot)', ...
    'StopFcn', 'fab_simulink_stop(bdroot)');
set_param(modelName, 'Description', ['Press Run: starts the MuJoCo sim in WSL ' ...
    '(settings in fab_settings.m) and steers it with the Controller block.']);

save_system(modelName, fullfile(here, [modelName '.slx']));
fprintf('Saved %s\n', fullfile(here, [modelName '.slx']));
end
