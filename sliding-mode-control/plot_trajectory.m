% Plot 3D path, 2D ground track, and tracking error for test1_standalone.slx.
clearvars -except out traj_name; close all; clc;

if ~exist('out', 'var')
    smc_dir = fileparts(mfilename('fullpath'));
    if ~isempty(smc_dir), addpath(smc_dir); end
    if ~bdIsLoaded('test1_standalone') && exist(fullfile(smc_dir, 'test1_standalone.slx'), 'file')
        load_system(fullfile(smc_dir, 'test1_standalone.slx'));
    end
    fprintf('Running simulation of "test1_standalone.slx" ...\n');
    out = sim('test1_standalone');
    fprintf('Simulation finished successfully!\n');
end

if ndims(out.pos_desired) == 3
    x_d = squeeze(out.pos_desired(1, 1, :));
    y_d = squeeze(out.pos_desired(2, 1, :));
    z_d = squeeze(out.pos_desired(3, 1, :));
elseif size(out.pos_desired, 2) == 3
    x_d = out.pos_desired(:, 1); y_d = out.pos_desired(:, 2); z_d = out.pos_desired(:, 3);
else
    x_d = out.pos_desired(1, :)'; y_d = out.pos_desired(2, :)'; z_d = out.pos_desired(3, :)';
end

x_a = out.pos_actual(:, 1); y_a = out.pos_actual(:, 2); z_a = out.pos_actual(:, 3);
x_d = x_d(:); y_d = y_d(:); z_d = z_d(:);
x_a = x_a(:); y_a = y_a(:); z_a = z_a(:);
if isprop(out, 't_sim') || isfield(out, 't_sim'), t = out.t_sim(:); else, t = linspace(0, 36, length(x_d))'; end

e_x = x_d - x_a; e_y = y_d - y_a; e_z = z_d - z_a;
e_3d = sqrt(e_x.^2 + e_y.^2 + e_z.^2);

idx_ss = t >= 3.5;
idx_set = find(e_3d > 0.05, 1, 'last'); if isempty(idx_set), idx_set = 1; end
t_set = t(min(idx_set + 1, length(t)));

psi_act_deg = wrapTo180_local(out.state_sim(:, 12) * 180 / pi);
w_max = max(out.state_sim(:, 13:16), [], 'all');

fprintf('\n==================================================\n');
fprintf('     3D TRAJECTORY CAPTURE & TRACKING METRICS     \n');
fprintf('==================================================\n');
fprintf('Initial 3D Position Offset : %6.2f m\n', e_3d(1));
fprintf('Initial Drone Heading psi0 : %6.1f deg\n', psi_act_deg(1));
fprintf('Capture Settling Time(<5cm): %6.2f s\n', t_set);
fprintf('Steady-State 3D RMSE (t>=3.5): %6.2f cm\n', sqrt(mean(e_3d(idx_ss).^2)) * 100);
fprintf('Steady-State Max Error     : %6.2f cm\n', max(e_3d(idx_ss)) * 100);
fprintf('Peak Rotor Speed           : %6.1f rad/s (Limit 1200)\n', w_max);
fprintf('==================================================\n\n');

% Figure 1: 3D View + 2D Ground Track w/ Heading Quivers
fig1 = figure('Name', '3D & 2D Multi-Loop Tracking', 'Color', 'w', 'Position', [60, 60, 1280, 620]);
try fig1.Theme = 'light'; catch, end
subplot(1, 2, 1); hold on; grid on; box on;
set(gca, 'Color', 'w', 'XColor', [0.15 0.15 0.15], 'YColor', [0.15 0.15 0.15], 'ZColor', [0.15 0.15 0.15]);
h1 = plot3(x_d, y_d, z_d, 'b--', 'LineWidth', 2.0, 'DisplayName', 'Desired Multi-Loop Ref.');
h2 = plot3(x_a, y_a, z_a, 'r-',  'LineWidth', 1.7, 'DisplayName', 'Actual Drone (Capture + Track)');
h3 = plot3(x_a(1), y_a(1), z_a(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', ...
           'DisplayName', sprintf('Drone Start (\\psi_0=%.0f^\\circ)', psi_act_deg(1)));
h4 = plot3(x_d(1), y_d(1), z_d(1), 'kd', 'MarkerSize', 8, 'MarkerFaceColor', 'k', 'DisplayName', 'Ref. Entry');
h5 = plot3(x_a(end), y_a(end), z_a(end), 'ms', 'MarkerSize', 9, 'MarkerFaceColor', 'm', 'DisplayName', 'Final Pose');
psi0_rad = out.state_sim(1, 12);
quiver3(x_a(1), y_a(1), z_a(1), 1.4*cos(psi0_rad), 1.4*sin(psi0_rad), 0, 0, ...
        'Color', [0 0.6 0], 'LineWidth', 2.2, 'MaxHeadSize', 0.6, 'DisplayName', 'Initial Heading');
xlabel('X (m)', 'FontWeight', 'bold', 'Color', 'k'); ylabel('Y (m)', 'FontWeight', 'bold', 'Color', 'k'); zlabel('Z (m)', 'FontWeight', 'bold', 'Color', 'k');
title(sprintf('3D Flight Path (Capture T_{set}=%.2fs | SS RMSE=%.2f cm)', t_set, sqrt(mean(e_3d(idx_ss).^2))*100), 'FontWeight', 'bold', 'Color', 'k');
legend([h1,h2,h3,h4,h5], 'Location', 'northeast', 'FontSize', 8.5, 'Color', 'w', 'TextColor', 'k');
view(42, 24);

subplot(1, 2, 2); hold on; grid on; box on; axis equal;
set(gca, 'Color', 'w', 'XColor', [0.15 0.15 0.15], 'YColor', [0.15 0.15 0.15]);
plot(x_d, y_d, 'b--', 'LineWidth', 2.2, 'DisplayName', 'Desired X-Y Track');
plot(x_a, y_a, 'r-',  'LineWidth', 1.5, 'DisplayName', 'Actual X-Y Track');
plot(x_a(1), y_a(1), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g', 'DisplayName', 'Drone Start');
plot(x_d(1), y_d(1), 'kd', 'MarkerSize', 7, 'MarkerFaceColor', 'k', 'DisplayName', 'Ref. Entry');
% Plot heading arrows every ~2.5s
step_q = max(1, round(2.5 / (t(2) - t(1))));
idx_q = 1:step_q:length(t);
quiver(x_a(idx_q), y_a(idx_q), 0.75*cos(out.state_sim(idx_q,12)), 0.75*sin(out.state_sim(idx_q,12)), 0, ...
       'Color', [0.05 0.55 0.35], 'LineWidth', 1.4, 'MaxHeadSize', 0.5, 'DisplayName', 'Drone Heading \psi(t)');
xlabel('X (m)', 'FontWeight', 'bold', 'Color', 'k'); ylabel('Y (m)', 'FontWeight', 'bold', 'Color', 'k');
title('2D Horizontal Track & Heading Evolution', 'FontWeight', 'bold', 'Color', 'k');
legend('Location', 'best', 'FontSize', 8.5, 'Color', 'w', 'TextColor', 'k');

% Figure 2: Time-Domain State + Yaw + Log Error Convergence
fig2 = figure('Name', 'Time Domain & Heading Convergence', 'Color', 'w', 'Position', [120, 80, 1150, 760]);
try fig2.Theme = 'light'; catch, end
subplot(5,1,1); set(gca,'Color','w','XColor','k','YColor','k'); plot(t,x_d,'b--','LineWidth',1.8); hold on; plot(t,x_a,'r-','LineWidth',1.4); grid on; ylabel('X (m)','FontWeight','bold','Color','k'); legend({'Desired','Actual'},'Color','w','TextColor','k'); title('Translational Capture, Heading Alignment & Tracking Error','FontWeight','bold','Color','k');
subplot(5,1,2); set(gca,'Color','w','XColor','k','YColor','k'); plot(t,y_d,'b--','LineWidth',1.8); hold on; plot(t,y_a,'r-','LineWidth',1.4); grid on; ylabel('Y (m)','FontWeight','bold','Color','k');
subplot(5,1,3); set(gca,'Color','w','XColor','k','YColor','k'); plot(t,z_d,'b--','LineWidth',1.8); hold on; plot(t,z_a,'r-','LineWidth',1.4); grid on; ylabel('Z (m)','FontWeight','bold','Color','k');
subplot(5,1,4); set(gca,'Color','w','XColor','k','YColor','k'); plot(t, psi_act_deg, 'm-', 'LineWidth', 1.6); grid on; ylabel('Heading \psi (deg)','FontWeight','bold','Color','k'); ylim([-190 190]);
subplot(5,1,5); set(gca,'Color','w','XColor','k','YColor','k'); semilogy(t, max(e_3d*100, 1e-2), 'k-', 'LineWidth', 1.6); grid on; yline(5.0, 'g--', '5 cm Settling');
xlabel('Time (s)','FontWeight','bold','Color','k'); ylabel('3D Err (cm)','FontWeight','bold','Color','k');

function deg = wrapTo180_local(deg)
    deg = mod(deg + 180, 360) - 180;
end
