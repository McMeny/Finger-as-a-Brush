function fab_simulink_stop(model) %#ok<INUSD>
% FAB_SIMULINK_STOP  Model StopFcn: stop the sim (if still running) and show its results.
%
% Runs when the model finishes or you press Stop. The results are also put in
% the base workspace as fab_result (summary = cost, cost terms, errors, laps).

link = FabSim.current();
if isempty(link) || ~isvalid(link), return; end
link.quit('Simulink stopped');
link.waitForExit(30);                 % the sim saves its analytics figure, then exits

result.summary = link.Summary;
result.info = link.Info;
result.log = table();                 % Simulink's own signals are in out.logsout
assignin('base', 'fab_result', result);

s = fab_settings();
s.matlab_plots = false;               % the Scope / logsout have Simulink's view
fab_show_results(result, s, link.PlotFile);

FabSim.current([]);
delete(link);
end
