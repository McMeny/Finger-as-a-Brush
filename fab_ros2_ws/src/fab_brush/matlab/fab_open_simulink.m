% FAB_OPEN_SIMULINK  Open the Simulink model; then press Run in the model.
%
% Pressing Run in the model starts the sim in WSL (settings from fab_settings.m),
% the Controller block steers the car, and the sim's results appear when it
% finishes (also in the workspace as fab_result). Stop ends the run and the sim.
%
% To use your own controller, open the model and replace the Controller block
% with your own blocks: inputs x, y, theta, v; outputs steer (rad), speed (m/s).

here = fileparts(mfilename('fullpath'));
addpath(here);
if ~isfile(fullfile(here, 'fab_bridge_example.slx'))
    build_fab_bridge_model();
end
open_system(fullfile(here, 'fab_bridge_example.slx'));
