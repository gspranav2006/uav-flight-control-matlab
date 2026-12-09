% Run all 4 trajectories in test1_standalone.slx and save comparison plot.
clear; close all; clc;

smc_dir = fileparts(mfilename('fullpath'));
if isempty(smc_dir), smc_dir = pwd; end
addpath(smc_dir);
model_name = 'test1_standalone';
if ~bdIsLoaded(model_name)
    load_system(fullfile(smc_dir, [model_name, '.slx']));
end

w_h = sqrt(9.81 / (4 * 2.98e-6));
ic_str = @(p, psi_deg) sprintf('[%g; %g; %g; 0;0;0; 0;0;0; 0;0; %g; %g;%g;%g;%g]', ...
    p(1), p(2), p(3), psi_deg*pi/180, w_h, w_h, w_h, w_h);

trajectories = {
    struct('id', 2, 'name', '5.3-Loop 3D Cylindrical Helix', ...
           'param', '[2.2, 0.924, 0.18, 2.5, 0, 0, 0.0, 1.0]', 'stop_time', '36.0', ...
           'p0', [1.2; -0.9; 2.0], 'psi0', 135, ...
           'desc', '5.3 loops R=2.2m, Z=2.5->9.0m, tangent yaw, p0=[1.2,-0.9,2.0], psi0=+135 deg'), ...
    struct('id', 3, 'name', '4.8-Loop Conical Descending Tornado', ...
           'param', '[3.2, 0.75, 9.0, 2.0, 36.0, 0.84, 0.0, 1.0]', 'stop_time', '36.0', ...
           'p0', [2.3; -0.6; 8.4], 'psi0', -90, ...
           'desc', '4.8 funnel coils R=3.2->0.75m, Z=9.0->2.0m, p0=[2.3,-0.6,8.4], psi0=-90 deg'), ...
    struct('id', 4, 'name', '4-Lap Ascending Tilted Figure-8', ...
           'param', '[2.5, 1.55, 0.45, 9.0, 0.22, 0.17, 0.0, 1.0]', 'stop_time', '36.0', ...
           'p0', [0.7; 0.6; 1.5], 'psi0', 165, ...
           'desc', '4 stacked Figure-8 laps Z=2.0->8.1m, p0=[0.7,0.6,1.5], psi0=+165 deg'), ...
    struct('id', 1, 'name', '4.5-Loop 3D Serpentine Slalom Climb', ...
           'param', '[0.55, 0.785, 0.16, 2.5, 1.8, 0.80, 0.0, 1.0]', 'stop_time', '36.0', ...
           'p0', [-0.8; -0.7; 2.0], 'psi0', -110, ...
           'desc', '4.5 slalom waves V=0.55m/s, Z=2.5->8.3m, p0=[-0.8,-0.7,2.0], psi0=-110 deg')
};

num_trajs = length(trajectories);
results = struct();

fig_master = figure('Name', 'Multi-Loop 3D Trajectory Comparison', 'Color', 'w', ...
                    'Position', [50, 40, 1280, 900]);
try fig_master.Theme = 'light'; catch, end

fprintf('=============================================================================================\n');
fprintf('         RUNNING MULTI-LOOP 3D QUADCOPTER SMC SUITE (VARIED INITIAL POSES & HEADINGS)        \n');
fprintf('=============================================================================================\n\n');

for k = 1:num_trajs
    tr = trajectories{k};
    fprintf('[%d/%d] Simulating "%s" ...\n', k, num_trajs, tr.name);
    fprintf('      %s\n', tr.desc);

    set_param([model_name, '/traj type'], 'Value', num2str(tr.id));
    set_param([model_name, '/param'], 'Value', tr.param);
    set_param([model_name, '/Integrator'], 'InitialCondition', ic_str(tr.p0, tr.psi0));
    set_param(model_name, 'StopTime', tr.stop_time);

    tic;
    out = sim(model_name);
    sim_cpu = toc;

    t_s = out.t_sim(:);
    pd_raw = squeeze(out.pos_desired(1:3, 1, :))';
    if size(pd_raw, 1) ~= length(t_s), pd_raw = squeeze(out.pos_desired)'; end
    x_d = pd_raw(:, 1); y_d = pd_raw(:, 2); z_d = pd_raw(:, 3);

    x_a = out.pos_actual(:, 1);
    y_a = out.pos_actual(:, 2);
    z_a = out.pos_actual(:, 3);

    e_x = x_d - x_a; e_y = y_d - y_a; e_z = z_d - z_a;
    e_3d = sqrt(e_x.^2 + e_y.^2 + e_z.^2);

    idx_ss = t_s >= 3.5;
    idx_set = find(e_3d > 0.05, 1, 'last'); if isempty(idx_set), idx_set = 1; end
    t_set = t_s(min(idx_set + 1, length(t_s)));

    results(k).name     = tr.name;
    results(k).init_err = e_3d(1);
    results(k).psi0_deg = tr.psi0;
    results(k).t_set    = t_set;
    results(k).ss_rmse  = sqrt(mean(e_3d(idx_ss).^2)) * 100;
    results(k).ss_max   = max(e_3d(idx_ss)) * 100;
    results(k).wmax     = max(out.state_sim(:, 13:16), [], 'all');

    fprintf('      Done in %.2f s CPU | Init=%.2f m -> Settled in %.2f s | SS RMSE=%.2f cm (Max=%.2f cm)\n\n', ...
            sim_cpu, results(k).init_err, t_set, results(k).ss_rmse, results(k).ss_max);

    subplot(2, 2, k); hold on; grid on; box on;
    set(gca, 'Color', 'w', 'XColor', [0.15 0.15 0.15], 'YColor', [0.15 0.15 0.15], 'ZColor', [0.15 0.15 0.15]);
    plot3(x_d, y_d, z_d, 'b--', 'LineWidth', 1.9, 'DisplayName', 'Desired Multi-Loop Ref.');
    plot3(x_a, y_a, z_a, 'r-',  'LineWidth', 1.6, 'DisplayName', 'Actual Drone (Capture + Track)');
    plot3(x_a(1), y_a(1), z_a(1), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g', ...
          'DisplayName', sprintf('Drone Start (\\psi_0=%d^\\circ)', tr.psi0));
    plot3(x_d(1), y_d(1), z_d(1), 'kd', 'MarkerSize', 7, 'MarkerFaceColor', 'k', ...
          'DisplayName', 'Ref. Entry');
    psi_r = tr.psi0 * pi / 180;
    quiver3(x_a(1), y_a(1), z_a(1), 1.1*cos(psi_r), 1.1*sin(psi_r), 0, 0, ...
            'Color', [0 0.6 0], 'LineWidth', 2.2, 'MaxHeadSize', 0.6, 'DisplayName', 'Initial Heading');

    title(sprintf('%s\nInit=%.2fm (\\psi_0=%d^\\circ) | T_{set}=%.2fs | SS RMSE=%.2f cm', ...
          tr.name, results(k).init_err, tr.psi0, t_set, results(k).ss_rmse), ...
          'FontSize', 10.5, 'FontWeight', 'bold', 'Color', 'k');
    xlabel('X (m)', 'FontSize', 9, 'FontWeight', 'bold', 'Color', 'k');
    ylabel('Y (m)', 'FontSize', 9, 'FontWeight', 'bold', 'Color', 'k');
    zlabel('Z (m)', 'FontSize', 9, 'FontWeight', 'bold', 'Color', 'k');
    z_all = [z_d; z_a]; zlim([min(z_all)-0.4, max(z_all)+1.6]);
    legend('Location', 'northeast', 'FontSize', 7.5, 'Color', 'w', 'TextColor', 'k');
    view(42, 24);
end

fprintf('=============================================================================================\n');
fprintf('                      MULTI-LOOP CONVERGENCE & STEADY-STATE PERFORMANCE                      \n');
fprintf('=============================================================================================\n');
fprintf('%-36s | %-8s | %-9s | %-9s | %-11s | %-9s\n', ...
        'Trajectory Name', 'Init Err', 'Init Psi0', 'T_set<5cm', 'SS RMSE', 'Max Rotor');
fprintf('---------------------------------------------------------------------------------------------\n');
for k = 1:num_trajs
    fprintf('%-36s | %5.2f m  | %5d deg | %6.2f s  | %6.2f cm   | %6.1f rad/s\n', ...
            results(k).name, results(k).init_err, results(k).psi0_deg, ...
            results(k).t_set, results(k).ss_rmse, results(k).wmax);
end
fprintf('=============================================================================================\n\n');
fig_dir = fullfile(smc_dir, 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
fig_out = fullfile(fig_dir, 'multi_trajectory_comparison.png');
saveas(fig_master, fig_out);
fprintf('Saved "%s".\n', fig_out);
