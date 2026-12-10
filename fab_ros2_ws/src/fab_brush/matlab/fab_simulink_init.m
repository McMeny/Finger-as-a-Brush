function fab_simulink_init(model)
% FAB_SIMULINK_INIT  Model InitFcn: start the sim and connect when you press Run.
%
% Runs before the model compiles, so the path and settings are in the base
% workspace in time (fab_path, fab_closed, fab_wheelbase, fab_max_steer,
% fab_speed, fab_ctrl_dt). Settings come from fab_settings.m.
% On "Update diagram" (Ctrl+D) it only makes placeholder values; no sim is started.

if isempty(which('fab_settings')), addpath(fileparts(mfilename('fullpath'))); end
s = fab_settings();

if ~strcmp(get_param(model, 'SimulationStatus'), 'initializing')
    if ~evalin('base', 'exist(''fab_path'', ''var'')')
        setVars(struct('path', zeros(2, 2), 'closed', false, 'wheelbase', 0.16, ...
            'max_steer', 0.5, 'speed', s.speed, 'ctrl_dt', 1 / s.ctrl_rate));
    end
    return
end

old = FabSim.current();
if ~isempty(old) && isvalid(old), delete(old); end

link = FabSim([], s.port);
if s.launch
    link.launchSim(s);
else
    fprintf('Waiting for a sim you started yourself (--controller matlab)...\n');
end
info = link.connect();
FabSim.current(link);                 % the FabSimBlock in the model uses this session
setVars(info);
assignin('base', 'fab_run_settings', s);
end


function setVars(info)
assignin('base', 'fab_path', info.path);
assignin('base', 'fab_closed', logical(info.closed));
assignin('base', 'fab_wheelbase', info.wheelbase);
assignin('base', 'fab_max_steer', info.max_steer);
assignin('base', 'fab_speed', info.speed);
assignin('base', 'fab_ctrl_dt', info.ctrl_dt);
end
