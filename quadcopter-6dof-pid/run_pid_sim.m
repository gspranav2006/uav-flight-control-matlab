% Runs quadcopter_pid.slx with Constants.m and plots position & attitude response.
clear; close all; clc;

pid_dir = fileparts(mfilename('fullpath'));
if isempty(pid_dir), pid_dir = pwd; end
addpath(pid_dir);

run(fullfile(pid_dir, 'Constants.m'));

model_name = 'quadcopter_pid';
model_file = fullfile(pid_dir, [model_name, '.slx']);
if ~bdIsLoaded(model_name)
    load_system(model_file);
end

target_xyz = [str2double(get_param([model_name, '/X - pos'], 'Value')), ...
              str2double(get_param([model_name, '/Y - pos'], 'Value')), ...
              str2double(get_param([model_name, '/Z- pos'], 'Value'))];

fprintf('Running "%s.slx" toward target [%.1f, %.1f, %.1f] m under wind noise ...\n', ...
        model_name, target_xyz(1), target_xyz(2), target_xyz(3));

simOut = sim(model_name, 'SaveState', 'on', 'StateSaveName', 'xout', ...
             'SaveFormat', 'StructureWithTime');

t = simOut.tout(:);
sigs = simOut.xout.signals;
pos = []; vel = []; att = [];
for k = 1:length(sigs)
    bname = sigs(k).blockName;
    if endsWith(bname, '/Integrator1'), pos = sigs(k).values; end
    if endsWith(bname, '/Integrator'),  vel = sigs(k).values; end
    if endsWith(bname, '/Integrator4'), att = sigs(k).values; end
end

% Compute step/tracking metrics against commanded target
pos_err = sqrt((pos(:,1) - target_xyz(1)).^2 + ...
               (pos(:,2) - target_xyz(2)).^2 + ...
               (pos(:,3) - target_xyz(3)).^2);
idx_ss = t >= 85.0;
os_pct = max(0, max([ (max(pos(:,1)) - target_xyz(1))/max(abs(target_xyz(1)),1), ...
                      (max(pos(:,2)) - target_xyz(2))/max(abs(target_xyz(2)),1), ...
                      (max(pos(:,3)) - target_xyz(3))/max(abs(target_xyz(3)),1) ]) * 100);

fprintf('Simulation complete (T_end = %.1f s, dt = %.3f s)\n', t(end), t(2)-t(1));
fprintf('  Final Position     : [%.2f, %.2f, %.2f] m (Target: [%.1f, %.1f, %.1f] m)\n', ...
        pos(end,1), pos(end,2), pos(end,3), target_xyz(1), target_xyz(2), target_xyz(3));
fprintf('  Max Axis Overshoot : %.2f %%\n', os_pct);
fprintf('  Steady-State Error : %.2f m RMSE (t >= 85 s)\n', sqrt(mean(pos_err(idx_ss).^2)));

fig_dir = fullfile(pid_dir, 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

fig = figure('Name', '6-DOF Cascaded PID Response', 'Color', 'w', 'Position', [80, 60, 1180, 680]);
try fig.Theme = 'light'; catch, end

subplot(2, 2, [1, 3]); hold on; grid on; box on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k');
plot3(pos(:,1), pos(:,2), pos(:,3), 'b-', 'LineWidth', 1.9, 'DisplayName', 'Actual Quadcopter Path');
plot3(pos(1,1), pos(1,2), pos(1,3), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g', 'DisplayName', 'Start [0, 0, 0]');
plot3(target_xyz(1), target_xyz(2), target_xyz(3), 'r*', 'MarkerSize', 12, 'LineWidth', 1.8, 'DisplayName', 'Target Setpoint');
xlabel('X (m)', 'FontWeight', 'bold', 'Color', 'k');
ylabel('Y (m)', 'FontWeight', 'bold', 'Color', 'k');
zlabel('Z (m)', 'FontWeight', 'bold', 'Color', 'k');
title('3D Flight Path (Cascaded PID + Trajectory Generator)', 'FontWeight', 'bold', 'Color', 'k');
legend('Location', 'northwest', 'Color', 'w', 'TextColor', 'k');
view(40, 24);

subplot(2, 2, 2); hold on; grid on; box on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
plot(t, pos(:,1), 'b-', 'LineWidth', 1.7, 'DisplayName', 'X (m)');
plot(t, pos(:,2), 'r-', 'LineWidth', 1.7, 'DisplayName', 'Y (m)');
plot(t, pos(:,3), 'g-', 'LineWidth', 1.7, 'DisplayName', 'Z (m)');
yline(target_xyz(1), 'b--', 'HandleVisibility', 'off');
yline(target_xyz(2), 'r--', 'HandleVisibility', 'off');
yline(target_xyz(3), 'g--', 'HandleVisibility', 'off');
xlabel('Time (s)', 'FontWeight', 'bold', 'Color', 'k');
ylabel('Position (m)', 'FontWeight', 'bold', 'Color', 'k');
title('Position Tracking vs. Commanded Waypoint', 'FontWeight', 'bold', 'Color', 'k');
legend('Location', 'southeast', 'Color', 'w', 'TextColor', 'k');

subplot(2, 2, 4); hold on; grid on; box on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
plot(t, att(:,1)*180/pi, 'b-', 'LineWidth', 1.4, 'DisplayName', 'Roll \phi');
plot(t, att(:,2)*180/pi, 'r-', 'LineWidth', 1.4, 'DisplayName', 'Pitch \theta');
plot(t, att(:,3)*180/pi, 'k-', 'LineWidth', 1.4, 'DisplayName', 'Yaw \psi');
xlabel('Time (s)', 'FontWeight', 'bold', 'Color', 'k');
ylabel('Angle (deg)', 'FontWeight', 'bold', 'Color', 'k');
title('Inner-Loop Attitude Stabilization Under Wind Noise', 'FontWeight', 'bold', 'Color', 'k');
legend('Location', 'northeast', 'Color', 'w', 'TextColor', 'k');

out_png = fullfile(fig_dir, 'pid_tracking_response.png');
exportgraphics(fig, out_png, 'Resolution', 250);
fprintf('Saved figure: %s\n', out_png);
