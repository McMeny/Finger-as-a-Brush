% FAB_PLAY  Press Run (F5) to drive the MuJoCo car with your MATLAB controller.
%
%   1. Settings (path, laps, speed, viewer, controller): edit fab_settings.m
%   2. Your controller: edit my_controller.m
%   3. Press Run here.
%
% MATLAB starts the sim in WSL, your controller steers the car, and the
% results (cost, errors, plots) appear here when it finishes.
% Ctrl+C stops the run and the sim.

result = fab_run(fab_settings());
