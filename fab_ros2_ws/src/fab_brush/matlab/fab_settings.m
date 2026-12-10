function s = fab_settings()
% FAB_SETTINGS  Run settings, used by fab_play (MATLAB) and the Simulink model.
% Edit the values below, then press Run in fab_play.m or in the Simulink model.

% ---- which path the car drives
s.path  = 'bicycle_model';  % 'bicycle_model' : your fab_sim/bicycle_model.py, on the path it
                     %                   loads (line 22 there); MATLAB steers instead of
                     %                   pure_pursuit. Target speed is the script's (1 m/s),
                     %                   not s.speed below; its MuJoCo window always opens.
                     % 'demo'   : built-in open S-curve (a finger-brush style stroke)
                     % 'stroke' : your finger-brush CSV in s.csv, driven as an open path
s.csv   = '';        % e.g. 'C:\...\src\fab_brush\strokes\stroke_20261202_101500.csv'
s.laps  = 2;         % (unused: no loop paths)

% ---- driving
s.speed      = 0.8;  % target speed (m/s), passed to your controller as info.speed
s.ctrl_rate  = 500;   % how often your controller runs (Hz); physics runs at 500 Hz

% ---- your controller (fab_play only; in Simulink it's the Controller block)
s.controller = @pid_pid_controller;

% ---- display
s.viewer       = true;   % open the MuJoCo 3D window (in WSL) while driving
s.python_plots = true;   % show the sim's analytics figure (cost terms etc.) afterwards
s.matlab_plots = true;   % also plot what MATLAB logged

% ---- connection (normally leave these)
s.launch     = true;     % true: MATLAB starts the sim in WSL for you
                         % false: start it yourself, e.g. ros2 run fab_brush drive_drawn_path --demo --controller matlab
s.port       = 5010;
s.wsl_distro = '';       % '' = your default WSL distro
end
