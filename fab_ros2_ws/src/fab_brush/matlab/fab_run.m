function result = fab_run(s)
% FAB_RUN  Start the MuJoCo sim, drive it with your MATLAB controller, show the results.
%
%   result = fab_run(fab_settings())
%
% You normally just press Run in fab_play.m. result has:
%   result.log      table of every control step (t, x, y, theta, v, steer, speed_cmd, drive)
%   result.summary  the sim's results: cost, cost terms, errors (mm), lap times
%   result.info     the run (path, closed, rates, limits)
%
% Stopping early (Ctrl+C, or an error in your controller) stops the sim too.

if nargin < 1, s = fab_settings(); end
here = fileparts(mfilename('fullpath'));
addpath(here);

link = FabSim([], s.port);
cleanup = onCleanup(@() stopLink(link));    % runs on finish, Ctrl+C or error
if s.launch
    link.launchSim(s);
else
    fprintf('Waiting for a sim you started yourself (--controller matlab)...\n');
end
info = link.connect();

% ---- the control loop: the sim waits for every reply
% Your controller can return a 4th output, drive (motor command -1..1): then
% MATLAB does the speed control and the sim's Python PID is bypassed.
% With 3 outputs (or drive = []), the sim's Python PID tracks `speed`.
mem = struct();
rows = zeros(0, 8);
hasDrive = nargout(s.controller) >= 4 || nargout(s.controller) < 0;
while true
    [st, done] = link.receive();
    if done, break; end
    drive = [];
    if hasDrive
        [steer, speed, mem, drive] = s.controller(st, info, mem);
    else
        [steer, speed, mem] = s.controller(st, info, mem);
    end
    link.send(st.k, steer, speed, drive);
    if isempty(drive), d = NaN; else, d = drive; end
    rows(end + 1, :) = [st.t, st.x, st.y, st.theta, st.v, steer, speed, d]; %#ok<AGROW>
end

result.log = array2table(rows, 'VariableNames', ...
    {'t', 'x', 'y', 'theta', 'v', 'steer', 'speed_cmd', 'drive'});
result.summary = link.Summary;
result.info = info;
if s.launch
    link.waitForExit(30);            % the sim saves its analytics figure, then exits
end
fab_show_results(result, s, link.PlotFile);
end


function stopLink(link)
% Stop the sim if we're leaving early; harmless after a normal finish.
if isvalid(link)
    link.quit('stopped in MATLAB');
    delete(link);
end
end
