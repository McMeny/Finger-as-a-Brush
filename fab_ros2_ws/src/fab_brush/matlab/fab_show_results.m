function fab_show_results(result, s, plotFile)
% FAB_SHOW_RESULTS  Print the sim's results and show the plots (used after every run).

sm = result.summary;
if isfield(sm, 'cost')
    fprintf(['\ncost %.3f = track %.3f + speed %.3f + smooth %.3f\n' ...
             'cross-track error: mean %.1f mm, RMS %.1f mm, max %.1f mm over %.1f s\n'], ...
        sm.cost, sm.w_track * sm.tracking, sm.w_speed * sm.speed, ...
        sm.w_smooth * sm.smoothness, sm.err_mean_mm, sm.err_rms_mm, sm.err_max_mm, sm.duration);
end
if isfield(sm, 'lap_times') && ~isempty(sm.lap_times)
    fprintf('lap times: %s s\n', strjoin(compose('%.2f', sm.lap_times(:)'), ', '));
end

if s.python_plots && nargin >= 3 && isfile(plotFile)
    img = imread(plotFile);
    figure('Name', 'Sim analytics (from the sim)', 'Color', 'w', ...
        'Position', [80 80 min(1500, size(img, 2)) min(820, size(img, 1))]);
    image(img); axis image off;
    set(gca, 'Position', [0 0 1 1]);
end

if s.matlab_plots && ~isempty(result.log)
    L = result.log;
    p = result.info.path;
    if result.info.closed, p = [p; p(1, :)]; end
    figure('Name', 'What MATLAB saw', 'Color', 'w');
    tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    nexttile([3 1]);
    plot(p(:, 1), p(:, 2), 'Color', [0.78 0.78 0.78], 'LineWidth', 5); hold on
    plot(L.x, L.y, 'Color', [0.15 0.49 0.88], 'LineWidth', 1.5);
    axis equal; grid on; box off
    xlabel('x (m)'); ylabel('y (m)'); legend('path', 'rear axle', 'Location', 'best');
    title('Trajectory');
    nexttile; plot(L.t, L.steer, 'Color', [0.96 0.45 0.19], 'LineWidth', 1.3);
    yline([-0.5 0.5], 'Color', [0.55 0.55 0.55]); grid on; box off
    ylabel('steer (rad)'); title('Steering command');
    nexttile; plot(L.t, L.v, 'Color', [0 0.66 0.53], 'LineWidth', 1.3); hold on
    plot(L.t, L.speed_cmd, 'Color', [0.55 0.55 0.55]); grid on; box off
    ylabel('speed (m/s)'); legend('measured', 'target', 'Location', 'best'); title('Speed');
    nexttile; plot(L.t, rad2deg(unwrap(L.theta)), 'Color', [0.42 0.30 0.89], 'LineWidth', 1.3);
    grid on; box off; xlabel('time (s)'); ylabel('heading (deg)'); title('Heading');
end
end
