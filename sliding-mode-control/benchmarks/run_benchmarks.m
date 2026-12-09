% Benchmark script comparing tanh SMC, sign SMC, and cascaded PID
% Models: test1_standalone.slx (16-state quadcopter) and closed-loop ODE checks
% Saves sim_data.json for plotting scripts.

clear; close all; clc;
bench_dir = fileparts(mfilename('fullpath'));
if isempty(bench_dir), bench_dir = pwd; end
proj_dir = fileparts(bench_dir);
out_dir  = bench_dir;
addpath(proj_dir);
cd(proj_dir);

dt = 0.005;
t36 = (0:dt:36.0)'; N36 = length(t36);
fig8_p = [2.5, 1.55, 0.45, 9.0, 0.22, 0.17, 0.0, 1.0];

cfg_smc  = struct('c',[2.7,2.7,5.2, 16.0,16.0,8.5], 'q',[2.7,2.7,6.5], 'q_att',[8.0,8.0,5.0], ...
                  'K',[3.5,3.5,10.5, 14.0,14.0,10.5], 'eps',[0.34, 0.06, 0.30], 'vcap',[1e6, 1e6, 1e6], 'mode', 'tanh');
cfg_sign = struct('c',[1.5,1.5,3.0, 10.0,10.0,5.0], 'q',[0,0,0], 'q_att',[0,0,0], ...
                  'K',[1.2,1.2,3.5,  8.0, 8.0,3.0], 'eps',[0, 0, 0], 'vcap',[1e6, 1e6, 1e6], 'mode', 'sign');
pid_cfg  = struct('Kp_xy',3.5,'Ki_xy',0.15,'Kd_xy',3.6,'Kp_z',7.0,'Ki_z',0.5,'Kd_z',5.0);

w_h = sqrt(9.81/(4*2.98e-6));
ic_str = @(p, psi_deg, w0) sprintf('[%g; %g; %g; 0;0;0; 0;0;0; 0;0; %g; %g;%g;%g;%g]', ...
    p(1), p(2), p(3), psi_deg*pi/180, w0, w0, w0, w0);

%% 1. Live Simulink Benchmark across 4 Clean Multi-Loop Maneuvers (Serpentine Climb in bottom-right slot 4)
load_system('test1_standalone.slx');
slx_trajs = {
    struct('id',2,'name','5.3-Loop 3D Cylindrical Helix',      'param','[2.2, 0.924, 0.18, 2.5, 0, 0, 0.0, 1.0]',         'p0',[ 1.2 -0.9 2.0],'psi0', 135), ...
    struct('id',3,'name','4.8-Loop Conical Descending Tornado','param','[3.2, 0.75, 9.0, 2.0, 36.0, 0.84, 0.0, 1.0]',  'p0',[ 2.3 -0.6 8.4],'psi0', -90), ...
    struct('id',4,'name','4-Lap Ascending Tilted Figure-8',    'param','[2.5, 1.55, 0.45, 9.0, 0.22, 0.17, 0.0, 1.0]',  'p0',[ 0.7  0.6 1.5],'psi0', 165), ...
    struct('id',1,'name','4.5-Loop Serpentine Slalom Climb', 'param','[0.55, 0.785, 0.16, 2.5, 1.8, 0.80, 0.0, 1.0]', 'p0',[-0.8 -0.7 2.0],'psi0',-110)
};

slx_metrics = repmat(struct('name','','p0',[0 0 0],'psi0_deg',0,'init_err_m',0,'t_settle',0, ...
    'ss_mean_cm',0,'ss_rmse_cm',0,'ss_max_cm',0,'ss_rmse_xyz',[0 0 0],'max_w',0,'pos_d',[],'pos_a',[],'psi_a',[]), 1, 4);
slx_fig8 = struct();

fprintf('=== [1/7] LIVE SIMULINK 4-TRAJECTORY BENCHMARK (test1_standalone.slx w/ Wind) ===\n');
for k = 1:4
    tr = slx_trajs{k};
    w0 = w_h * (tr.p0(3) > 0.05);
    set_param('test1_standalone/traj type', 'Value', num2str(tr.id));
    set_param('test1_standalone/param', 'Value', tr.param);
    set_param('test1_standalone/Integrator', 'InitialCondition', ic_str(tr.p0, tr.psi0, w0));
    set_param('test1_standalone', 'StopTime', '36.0');
    out = sim('test1_standalone');
    t_s = out.t_sim(:);
    pd_raw = squeeze(out.pos_desired(1:3,1,:))';
    if size(pd_raw,1) ~= length(t_s), pd_raw = squeeze(out.pos_desired)'; end
    pa = out.pos_actual;
    ex = pd_raw(:,1)-pa(:,1); ey = pd_raw(:,2)-pa(:,2); ez = pd_raw(:,3)-pa(:,3);
    e3 = sqrt(ex.^2+ey.^2+ez.^2);
    idx_ss = t_s >= 3.5;
    idx_set = find(e3 > 0.05, 1, 'last'); if isempty(idx_set), idx_set=1; end
    t_set = t_s(min(idx_set+1, length(t_s)));

    slx_metrics(k).name        = tr.name;
    slx_metrics(k).p0          = tr.p0;
    slx_metrics(k).psi0_deg    = tr.psi0;
    slx_metrics(k).init_err_m  = e3(1);
    slx_metrics(k).t_settle    = t_set;
    slx_metrics(k).ss_mean_cm  = mean(e3(idx_ss))*100;
    slx_metrics(k).ss_rmse_cm  = rms(e3(idx_ss))*100;
    slx_metrics(k).ss_max_cm   = max(e3(idx_ss))*100;
    slx_metrics(k).ss_rmse_xyz = [rms(ex(idx_ss)), rms(ey(idx_ss)), rms(ez(idx_ss))]*100;
    slx_metrics(k).max_w       = max(out.state_sim(:,13:16), [], 'all');
    slx_metrics(k).pos_d       = pd_raw(1:4:end, :);
    slx_metrics(k).pos_a       = pa(1:4:end, :);
    slx_metrics(k).psi_a       = out.state_sim(1:4:end, 12);

    fprintf('  %-34s | Init=%.2fm, psi0=%4d deg | Tset=%.2fs | SS RMSE=%.2f cm (Max=%.2f) | wmax=%.1f rad/s\n', ...
        tr.name, e3(1), tr.psi0, t_set, slx_metrics(k).ss_rmse_cm, slx_metrics(k).ss_max_cm, slx_metrics(k).max_w);

    if tr.id == 4
        st_sim = out.state_sim; n_s = length(t_s);
        att_req_s = zeros(n_s, 3); U_s = zeros(n_s, 4);
        for j = 1:n_s
            [~, vd, ad, psd] = traj_pt(t_s(j), fig8_p);
            [U_j, ~, att_r_j] = ctrl_all('smc', st_sim(j,1:3)'-pd_raw(j,:)', st_sim(j,4:6)'-vd, st_sim(j,:)', ad, psd, [0;0;0], cfg_smc, []);
            att_req_s(j,:) = att_r_j'; U_s(j,:) = U_j';
        end
        slx_fig8.t     = t_s;
        slx_fig8.pos_d = pd_raw;
        slx_fig8.pos_a = pa;
        slx_fig8.att_d = att_req_s * 180/pi;
        slx_fig8.att_a = [st_sim(:,10:11)*180/pi, wrapTo180_loc(st_sim(:,12)*180/pi)];
        slx_fig8.w_act = st_sim(:,13:16);
        slx_fig8.U     = U_s;
    end
end

%% 2. Live Simulink 6-IC Clean Fast Capture Study on 5.3-Loop Cylindrical Helix
fprintf('\n=== [2/7] LIVE SIMULINK 6-IC CLEAN FAST CONVERGENCE ON 5.3-LOOP HELIX ===\n');
helix_param = '[2.2, 0.924, 0.18, 2.5, 0, 0, 0.0, 1.0]';
set_param('test1_standalone/traj type', 'Value', '2');
set_param('test1_standalone/param', 'Value', helix_param);
set_param('test1_standalone', 'StopTime', '36.0');

ics_mat = [
    1.2, -0.9, 2.0,  135;
    3.1, -0.8, 2.1,  -90;
    1.4,  0.9, 3.0,  180;
    3.0,  0.8, 2.9, -150;
    1.3,  0.1, 1.8,   60;
    3.2, -0.1, 3.1, -175
];
multi_ic = repmat(struct('p0',[0 0 0],'psi0_deg',0,'init_err_m',0,'t_settle',0,'ss_rmse_cm',0,'max_w',0, ...
                         'pos_a',[],'e3_cm',[],'psi_deg',[],'psi_err_deg',[]), 1, size(ics_mat,1));
ref_helix = [];
t_helix = [];

for j = 1:size(ics_mat,1)
    p0 = ics_mat(j,1:3); psi0_d = ics_mat(j,4);
    w0 = w_h * (p0(3) > 0.05);
    set_param('test1_standalone/Integrator', 'InitialCondition', ic_str(p0, psi0_d, w0));
    out = sim('test1_standalone');
    t_s = out.t_sim(:);
    pd_h = squeeze(out.pos_desired(1:3,1,:))';
    if size(pd_h,1) ~= length(t_s), pd_h = squeeze(out.pos_desired)'; end
    pa_h = out.pos_actual;
    e3 = vecnorm(pd_h - pa_h, 2, 2);
    idx_ss = t_s >= 3.5;
    idx_set = find(e3 > 0.05, 1, 'last'); if isempty(idx_set), idx_set=1; end
    t_set = t_s(min(idx_set+1, length(t_s)));
    psi_d_h = 0.924 * t_s + pi/2;
    epsi = atan2(sin(out.state_sim(:,12) - psi_d_h), cos(out.state_sim(:,12) - psi_d_h)) * 180/pi;

    multi_ic(j).p0         = p0;
    multi_ic(j).psi0_deg   = psi0_d;
    multi_ic(j).init_err_m = e3(1);
    multi_ic(j).t_settle   = t_set;
    multi_ic(j).ss_rmse_cm = rms(e3(idx_ss))*100;
    multi_ic(j).max_w      = max(out.state_sim(:,13:16), [], 'all');
    multi_ic(j).pos_a      = pa_h(1:4:end, :);
    multi_ic(j).e3_cm      = e3(1:4:end) * 100;
    multi_ic(j).psi_deg    = wrapTo180_loc(out.state_sim(1:4:end,12)*180/pi);
    multi_ic(j).psi_err_deg= epsi(1:4:end);
    if j == 1
        ref_helix = pd_h(1:4:end, :);
        t_helix = t_s(1:4:end);
    end
    fprintf('  IC%d [%4.1f,%4.1f,%4.1f | %4d deg] -> Init=%.2fm | Tset=%.2fs | SS RMSE=%.2f cm | wmax=%.1f\n', ...
        j, p0(1), p0(2), p0(3), psi0_d, e3(1), t_set, multi_ic(j).ss_rmse_cm, multi_ic(j).max_w);
end

% Restore default saved Traj 4 state in model cleanly
set_param('test1_standalone/traj type', 'Value', '4');
set_param('test1_standalone/param', 'Value', slx_trajs{3}.param);
set_param('test1_standalone/Integrator', 'InitialCondition', ic_str(slx_trajs{3}.p0, slx_trajs{3}.psi0, w_h));
save_system('test1_standalone');
close_system('test1_standalone', 0);

%% 3. Chattering Comparison (4-Lap Figure-8, Zero Wind, matched manifold start)
fprintf('\n=== [3/7] CHATTERING & TANH BOUNDARY LAYER TRADEOFF ===\n');
[~, v0_f8] = traj_pt(0, fig8_p);
res_bl_nom   = sim_traj(t36, fig8_p, zeros(3,N36), [0;0;2.0], v0_f8, 0, 1.0, 1.0, 'smc', cfg_smc, []);
res_sign_nom = sim_traj(t36, fig8_p, zeros(3,N36), [0;0;2.0], v0_f8, 0, 1.0, 1.0, 'smc', cfg_sign, []);
en_bl   = vecnorm(res_bl_nom.pos_d - res_bl_nom.pos, 2, 2)*100;
en_sign = vecnorm(res_sign_nom.pos_d - res_sign_nom.pos, 2, 2)*100;
fprintf('  Pure sign(s) SMC: Mean=%.3f cm, Max=%.3f cm, dU2_std=%.5f Nm\n', mean(en_sign), max(en_sign), std(diff(res_sign_nom.U(:,2))));
fprintf('  Tuned tanh BL SMC: Mean=%.3f cm, Max=%.3f cm, dU2_std=%.5f Nm\n', mean(en_bl), max(en_bl), std(diff(res_bl_nom.U(:,2))));

rng(42); vw_stress = zeros(3, N36); alpha_d = dt / 0.5;
wx = randn(1,N36); wy = randn(1,N36); wz = randn(1,N36);
for k = 2:N36
    vw_stress(1,k) = (1-alpha_d)*vw_stress(1,k-1) + alpha_d*4.5*wx(k);
    vw_stress(2,k) = (1-alpha_d)*vw_stress(2,k-1) + alpha_d*4.5*wy(k);
    vw_stress(3,k) = (1-alpha_d)*vw_stress(3,k-1) + alpha_d*2.5*wz(k);
end
vw_stress(1, t36>=8  & t36<=15) = vw_stress(1, t36>=8  & t36<=15) + 6.0;
vw_stress(3, t36>=14 & t36<=22) = vw_stress(3, t36>=14 & t36<=22) + 2.5;
vw_stress(2, t36>=21 & t36<=29) = vw_stress(2, t36>=21 & t36<=29) - 5.0;

phi_scales = [0.10, 0.25, 0.50, 1.00, 2.00, 3.50, 5.00];
sweep_phi_att = zeros(size(phi_scales)); sweep_nom_rmse = zeros(size(phi_scales));
sweep_stress_rmse = zeros(size(phi_scales)); sweep_du2_std = zeros(size(phi_scales));
for i = 1:length(phi_scales)
    sc = phi_scales(i); c_tmp = cfg_smc; c_tmp.eps = [0.34*sc, 0.06*sc, 0.30*sc];
    rn_t = sim_traj(t36, fig8_p, zeros(3,N36), [0;0;2.0], v0_f8, 0, 1.0, 1.0, 'smc', c_tmp, []);
    rp_t = sim_traj(t36, fig8_p, vw_stress,    [0;0;2.0], v0_f8, 0, 1.2, 1.2, 'smc', c_tmp, []);
    sweep_phi_att(i)     = c_tmp.eps(3);
    sweep_nom_rmse(i)    = rms(vecnorm(rn_t.pos_d - rn_t.pos, 2, 2))*100;
    sweep_stress_rmse(i) = rms(vecnorm(rp_t.pos_d - rp_t.pos, 2, 2))*100;
    sweep_du2_std(i)     = std(diff(rn_t.U(:,2)));
    fprintf('  Phi_att=%.4f -> Nom RMSE=%.3f cm | Stress+20%% RMSE=%.2f cm | dU2_std=%.5f Nm\n', ...
        sweep_phi_att(i), sweep_nom_rmse(i), sweep_stress_rmse(i), sweep_du2_std(i));
end

%% 4. Step Responses & Time-Scale Separation
fprintf('\n=== [4/7] STEP RESPONSES & TIME-SCALE SEPARATION ===\n');
t6 = (0:dt:6.0)';
st_att     = sim_att_step(t6, cfg_smc);
st_pos_smc = sim_pos_step(t6, cfg_smc, [2.0; 0; 5.0]);
st_pos_pid = sim_pos_step_pid(t6, pid_cfg);

tr_att = t6(find(st_att.att(:,1)>=0.9*15*pi/180,1)) - t6(find(st_att.att(:,1)>=0.1*15*pi/180,1));
ts_att = t6(find(abs(st_att.att(:,1)-15*pi/180)>0.02*15*pi/180,1,'last'));
os_att = max(0,(max(st_att.att(:,1))-15*pi/180)/(15*pi/180)*100);

tr_pos_smc = t6(find(st_pos_smc.pos(:,1)>=1.8,1)) - t6(find(st_pos_smc.pos(:,1)>=0.2,1));
ts_pos_smc = t6(find(abs(st_pos_smc.pos(:,1)-2.0)>0.04,1,'last'));
os_pos_smc = max(0,(max(st_pos_smc.pos(:,1))-2.0)/2.0*100);

tr_pos_pid = t6(find(st_pos_pid.pos(:,1)>=1.8,1)) - t6(find(st_pos_pid.pos(:,1)>=0.2,1));
idx_sp = find(abs(st_pos_pid.pos(:,1)-2.0)>0.04,1,'last'); if isempty(idx_sp), ts_pos_pid=6.0; else, ts_pos_pid=t6(idx_sp); end
os_pos_pid = max(0,(max(st_pos_pid.pos(:,1))-2.0)/2.0*100);

fprintf('  Inner Roll (0->15 deg): Tr=%.3fs, Ts(2%%)=%.3fs, OS=%.1f%%\n', tr_att, ts_att, os_att);
fprintf('  Outer X SMC (0->2 m):   Tr=%.3fs, Ts(2%%)=%.3fs, OS=%.1f%% (Ratio=%.1fx)\n', tr_pos_smc, ts_pos_smc, os_pos_smc, ts_pos_smc/ts_att);
fprintf('  Outer X PID (0->2 m):   Tr=%.3fs, Ts(2%%)=%.3fs, OS=%.1f%%\n', tr_pos_pid, ts_pos_pid, os_pos_pid);

%% 5. Crisp Linear Sliding-Mode Phase Portraits (Outer Z & Inner Roll, tanh)
fprintf('\n=== [5/7] PHASE PORTRAITS ===\n');
t_pp_outer = (0:dt:2.2)';
ics_outer = [-0.85 0.0; -0.60 -1.5; -0.40 1.8; 0.70 0.0; 0.50 1.4; 0.38 -1.5];
pp_outer = cell(size(ics_outer,1), 1);
for i = 1:size(ics_outer,1)
    r = sim_pos_z_ic(t_pp_outer, cfg_smc, ics_outer(i,1), ics_outer(i,2));
    pp_outer{i} = struct('e', r.ez, 'edot', r.ezd);
end

t_pp_inner = (0:0.002:1.0)';
ics_inner_deg = [-20 0; -15 80; -10 -70; 20 0; 15 -80; 10 70];
pp_inner = cell(size(ics_inner_deg,1), 1);
for i = 1:size(ics_inner_deg,1)
    r = sim_att_ic(t_pp_inner, cfg_smc, ics_inner_deg(i,1)*pi/180, ics_inner_deg(i,2)*pi/180);
    pp_inner{i} = struct('e', r.ephi, 'edot', r.ephid);
end

%% 6. Robustness Stress Tests on 4-Lap Ascending Figure-8 (36s, SMC vs Fair PID)
fprintf('\n=== [6/7] ROBUSTNESS BENCHMARK ON 4-LAP FIGURE-8: SMC vs PID ===\n');
res_pid_nom = sim_traj(t36, fig8_p, zeros(3,N36), [0;0;2.0], v0_f8, 0, 1.0, 1.0, 'pid', [], pid_cfg);
res_smc_p20 = sim_traj(t36, fig8_p, vw_stress,    [0;0;2.0], v0_f8, 0, 1.2, 1.2, 'smc', cfg_smc, []);
res_pid_p20 = sim_traj(t36, fig8_p, vw_stress,    [0;0;2.0], v0_f8, 0, 1.2, 1.2, 'pid', [], pid_cfg);
res_smc_m20 = sim_traj(t36, fig8_p, vw_stress,    [0;0;2.0], v0_f8, 0, 0.8, 0.8, 'smc', cfg_smc, []);
res_pid_m20 = sim_traj(t36, fig8_p, vw_stress,    [0;0;2.0], v0_f8, 0, 0.8, 0.8, 'pid', [], pid_cfg);

print_cmp('Nominal (Zero Wind)',    res_bl_nom,  res_pid_nom);
print_cmp('+20% m,J + Wind Gusts',  res_smc_p20, res_pid_p20);
print_cmp('-20% m,J + Wind Gusts',  res_smc_m20, res_pid_m20);

%% 7. Export JSON
export = struct();
export.slx_metrics = slx_metrics;
export.slx_fig8    = slx_fig8;
export.t_helix     = t_helix;
export.ref_helix   = ref_helix;
export.multi_ic    = multi_ic;
export.t36         = t36;
export.vw_stress   = vw_stress';
export.fig8_ref    = res_bl_nom.pos_d;

export.chatter.sign_U     = res_sign_nom.U;
export.chatter.bl_U       = res_bl_nom.U;
export.chatter.sign_s_pos = res_sign_nom.s_pos;
export.chatter.sign_s_att = res_sign_nom.s_att;
export.chatter.bl_s_pos   = res_bl_nom.s_pos;
export.chatter.bl_s_att   = res_bl_nom.s_att;
export.chatter.sign_w     = res_sign_nom.w;
export.chatter.bl_w       = res_bl_nom.w;

export.sweep.phi_att     = sweep_phi_att;
export.sweep.nom_rmse    = sweep_nom_rmse;
export.sweep.stress_rmse = sweep_stress_rmse;
export.sweep.du2_std     = sweep_du2_std;

export.steps.t6      = t6;
export.steps.att_smc = st_att.att(:,1)*180/pi;
export.steps.pos_smc = st_pos_smc.pos(:,1);
export.steps.pos_pid = st_pos_pid.pos(:,1);
export.steps.metrics = struct('tr_att',tr_att,'ts_att',ts_att,'os_att',os_att, ...
                              'tr_pos_smc',tr_pos_smc,'ts_pos_smc',ts_pos_smc,'os_pos_smc',os_pos_smc, ...
                              'tr_pos_pid',tr_pos_pid,'ts_pos_pid',ts_pos_pid,'os_pos_pid',os_pos_pid, ...
                              'ratio', ts_pos_smc/ts_att);

export.phase.outer = pp_outer;
export.phase.inner = pp_inner;

export.rob.smc_nom_pos = res_bl_nom.pos;
export.rob.pid_nom_pos = res_pid_nom.pos;
export.rob.smc_p20_pos = res_smc_p20.pos;
export.rob.pid_p20_pos = res_pid_p20.pos;
export.rob.smc_m20_pos = res_smc_m20.pos;
export.rob.pid_m20_pos = res_pid_m20.pos;
export.rob.psi_ref     = res_smc_p20.psi_d*180/pi;
export.rob.smc_p20_psi = res_smc_p20.att(:,3)*180/pi;
export.rob.pid_p20_psi = res_pid_p20.att(:,3)*180/pi;

json_str = jsonencode(export);
fid = fopen(fullfile(out_dir, 'sim_data.json'), 'w');
fwrite(fid, json_str, 'char');
fclose(fid);
fprintf('\n=== [7/7] Exported benchmark dataset to %s (%0.2f MB) ===\n', ...
    fullfile(out_dir, 'sim_data.json'), length(json_str)/1e6);

%% Local Helpers
function d = wrapTo180_loc(d)
    d = mod(d + 180, 360) - 180;
end

function print_cmp(label, rs, rp)
    es = abs(rs.pos_d - rs.pos)*100; ep = abs(rp.pos_d - rp.pos)*100;
    es3 = vecnorm(es,2,2); ep3 = vecnorm(ep,2,2);
    fprintf('  %-22s | SMC: 3D RMSE=%.2f cm (Max=%.2f) [X=%.2f, Y=%.2f, Z=%.2f] | PID: 3D RMSE=%.2f cm (Max=%.2f) [X=%.2f, Y=%.2f, Z=%.2f]\n', ...
        label, rms(es3), max(es3), rms(es(:,1)), rms(es(:,2)), rms(es(:,3)), ...
               rms(ep3), max(ep3), rms(ep(:,1)), rms(ep(:,2)), rms(ep(:,3)));
end

function res = sim_att_step(t_vec, cfg)
    N=length(t_vec); dt=t_vec(2)-t_vec(1); w_h=sqrt(9.81/(4*2.98e-6));
    st=zeros(16,1); st(3)=5; st(13:16)=w_h; res.att=zeros(N,3);
    for k=1:N
        res.att(k,:)=st(10:12)';
        if k<N
            [~,wc1]=att_wc(9.81,[15*pi/180;0;0],st,cfg); k1=dyn(wc1,[0;0;0],st,1,1);
            s2=st+0.5*dt*k1; [~,wc2]=att_wc(9.81,[15*pi/180;0;0],s2,cfg); k2=dyn(wc2,[0;0;0],s2,1,1);
            s3=st+0.5*dt*k2; [~,wc3]=att_wc(9.81,[15*pi/180;0;0],s3,cfg); k3=dyn(wc3,[0;0;0],s3,1,1);
            s4=st+dt*k3;     [~,wc4]=att_wc(9.81,[15*pi/180;0;0],s4,cfg); k4=dyn(wc4,[0;0;0],s4,1,1);
            st=st+(dt/6)*(k1+2*k2+2*k3+k4);
        end
    end
end

function res = sim_att_ic(t_vec, cfg, phi0, p0)
    N=length(t_vec); dt=t_vec(2)-t_vec(1); w_h=sqrt(9.81/(4*2.98e-6));
    st=zeros(16,1); st(3)=5; st(10)=phi0; st(7)=p0; st(13:16)=w_h;
    res.ephi=zeros(N,1); res.ephid=zeros(N,1);
    for k=1:N
        res.ephi(k)=st(10); res.ephid(k)=st(7);
        if k<N
            [~,wc1]=att_wc(9.81,[0;0;0],st,cfg); k1=dyn(wc1,[0;0;0],st,1,1);
            s2=st+0.5*dt*k1; [~,wc2]=att_wc(9.81,[0;0;0],s2,cfg); k2=dyn(wc2,[0;0;0],s2,1,1);
            s3=st+0.5*dt*k2; [~,wc3]=att_wc(9.81,[0;0;0],s3,cfg); k3=dyn(wc3,[0;0;0],s3,1,1);
            s4=st+dt*k3;     [~,wc4]=att_wc(9.81,[0;0;0],s4,cfg); k4=dyn(wc4,[0;0;0],s4,1,1);
            st=st+(dt/6)*(k1+2*k2+2*k3+k4);
        end
    end
end

function [U, wc] = att_wc(U1, att_r, st, cfg)
    Ix=8.1e-3; Iy=8.1e-3; Iz=14.2e-3; J=6.0e-5; b=2.98e-6; d=1.14e-7; l=0.225;
    phi=st(10); theta=st(11); psi=st(12); p=st(7); q=st(8); r=st(9); w=st(13:16); w_r=-w(1)+w(2)-w(3)+w(4);
    c4=cfg.c(4); c5=cfg.c(5); c6=cfg.c(6); K4=cfg.K(4); K5=cfg.K(5); K6=cfg.K(6); ea=cfg.eps(3);
    q4=cfg.q_att(1); q5=cfg.q_att(2); q6=cfg.q_att(3);
    s4=c4*(phi-att_r(1))+p; s5=c5*(theta-att_r(2))+q; s6=c6*atan2(sin(psi-att_r(3)),cos(psi-att_r(3)))+r;
    if ea > 0
        sw4 = tanh(s4/ea); sw5 = tanh(s5/ea); sw6 = tanh(s6/ea);
    else
        sw4 = sign(s4); sw5 = sign(s5); sw6 = sign(s6);
    end
    U2=Ix*(-((Iy-Iz)/Ix)*q*r+(J*w_r/Ix)*q-c4*p-q4*s4-K4*sw4);
    U3=Iy*(-((Iz-Ix)/Iy)*p*r-(J*w_r/Iy)*p-c5*q-q5*s5-K5*sw5);
    U4=max(min(Iz*(-((Ix-Iy)/Iz)*p*q-c6*r-q6*s6-K6*sw6),0.10),-0.10); U=[U1;U2;U3;U4];
    wc=[sqrt(max(0,(U1/(4*b))+(U2/(2*sqrt(2)*l*b))-(U3/(2*sqrt(2)*l*b))+(U4/(4*d))));
        sqrt(max(0,(U1/(4*b))-(U2/(2*sqrt(2)*l*b))-(U3/(2*sqrt(2)*l*b))-(U4/(4*d))));
        sqrt(max(0,(U1/(4*b))-(U2/(2*sqrt(2)*l*b))+(U3/(2*sqrt(2)*l*b))+(U4/(4*d))));
        sqrt(max(0,(U1/(4*b))+(U2/(2*sqrt(2)*l*b))+(U3/(2*sqrt(2)*l*b))-(U4/(4*d))))];
end

function res = sim_pos_step(t_vec, cfg, pd)
    N=length(t_vec); dt=t_vec(2)-t_vec(1); w_h=sqrt(9.81/(4*2.98e-6));
    st=zeros(16,1); st(3)=5; st(13:16)=w_h; res.pos=zeros(N,3);
    for k=1:N
        res.pos(k,:)=st(1:3)';
        if k<N
            [~,wc1]=ctrl_all('smc',st(1:3)-pd,st(4:6),st,[0;0;0],0,[0;0;0],cfg,[]); k1=dyn(wc1,[0;0;0],st,1,1);
            s2=st+0.5*dt*k1; [~,wc2]=ctrl_all('smc',s2(1:3)-pd,s2(4:6),s2,[0;0;0],0,[0;0;0],cfg,[]); k2=dyn(wc2,[0;0;0],s2,1,1);
            s3=st+0.5*dt*k2; [~,wc3]=ctrl_all('smc',s3(1:3)-pd,s3(4:6),s3,[0;0;0],0,[0;0;0],cfg,[]); k3=dyn(wc3,[0;0;0],s3,1,1);
            s4=st+dt*k3;     [~,wc4]=ctrl_all('smc',s4(1:3)-pd,s4(4:6),s4,[0;0;0],0,[0;0;0],cfg,[]); k4=dyn(wc4,[0;0;0],s4,1,1);
            st=st+(dt/6)*(k1+2*k2+2*k3+k4);
        end
    end
end

function res = sim_pos_z_ic(t_vec, cfg, ez0, ezd0)
    N=length(t_vec); dt=t_vec(2)-t_vec(1); w_h=sqrt(9.81/(4*2.98e-6));
    st=zeros(16,1); st(3)=5+ez0; st(6)=ezd0; st(13:16)=w_h; pd=[0;0;5];
    res.ez=zeros(N,1); res.ezd=zeros(N,1);
    for k=1:N
        res.ez(k)=st(3)-5; res.ezd(k)=st(6);
        if k<N
            [~,wc1]=ctrl_all('smc',st(1:3)-pd,st(4:6),st,[0;0;0],0,[0;0;0],cfg,[]); k1=dyn(wc1,[0;0;0],st,1,1);
            s2=st+0.5*dt*k1; [~,wc2]=ctrl_all('smc',s2(1:3)-pd,s2(4:6),s2,[0;0;0],0,[0;0;0],cfg,[]); k2=dyn(wc2,[0;0;0],s2,1,1);
            s3=st+0.5*dt*k2; [~,wc3]=ctrl_all('smc',s3(1:3)-pd,s3(4:6),s3,[0;0;0],0,[0;0;0],cfg,[]); k3=dyn(wc3,[0;0;0],s3,1,1);
            s4=st+dt*k3;     [~,wc4]=ctrl_all('smc',s4(1:3)-pd,s4(4:6),s4,[0;0;0],0,[0;0;0],cfg,[]); k4=dyn(wc4,[0;0;0],s4,1,1);
            st=st+(dt/6)*(k1+2*k2+2*k3+k4);
        end
    end
end

function res = sim_pos_step_pid(t_vec, pcfg)
    N=length(t_vec); dt=t_vec(2)-t_vec(1); w_h=sqrt(9.81/(4*2.98e-6));
    st=zeros(16,1); st(3)=5; st(13:16)=w_h; pd=[2.0;0;5.0]; ie=[0;0;0]; res.pos=zeros(N,3);
    for k=1:N
        res.pos(k,:)=st(1:3)'; e=st(1:3)-pd;
        if k<N
            [~,wc1]=ctrl_all('pid',e,st(4:6),st,[0;0;0],0,ie,[],pcfg); k1=dyn(wc1,[0;0;0],st,1,1);
            s2=st+0.5*dt*k1; [~,wc2]=ctrl_all('pid',s2(1:3)-pd,s2(4:6),s2,[0;0;0],0,ie,[],pcfg); k2=dyn(wc2,[0;0;0],s2,1,1);
            s3=st+0.5*dt*k2; [~,wc3]=ctrl_all('pid',s3(1:3)-pd,s3(4:6),s3,[0;0;0],0,ie,[],pcfg); k3=dyn(wc3,[0;0;0],s3,1,1);
            s4=st+dt*k3;     [~,wc4]=ctrl_all('pid',s4(1:3)-pd,s4(4:6),s4,[0;0;0],0,ie,[],pcfg); k4=dyn(wc4,[0;0;0],s4,1,1);
            st=st+(dt/6)*(k1+2*k2+2*k3+k4);
            ie=max(min(ie+dt*e.*(abs(e)<0.5), 1.5), -1.5);
        end
    end
end

function res = sim_traj(t_vec, params, vw, p0, v0, psi0, ms, Is, mode, cfg, pcfg)
    N=length(t_vec); dt=t_vec(2)-t_vec(1); w_h=sqrt(9.81/(4*2.98e-6));
    st=zeros(16,1); st(1:3)=p0; st(4:6)=v0; st(12)=psi0; st(13:16)=w_h; ie=[0;0;0];
    res.pos=zeros(N,3); res.pos_d=zeros(N,3); res.att=zeros(N,3); res.psi_d=zeros(N,1);
    res.U=zeros(N,4); res.w=zeros(N,4); res.s_pos=zeros(N,3); res.s_att=zeros(N,3);
    for k=1:N
        t=t_vec(k); [pd,vd,ad,psd,psdd,psddd]=traj_pt(t,params); ep=st(1:3)-pd;
        [U,wc1,~,sp,sa]=ctrl_all(mode,ep,st(4:6)-vd,st,ad,[psd;psdd;psddd],ie,cfg,pcfg);
        res.pos(k,:)=st(1:3)'; res.pos_d(k,:)=pd'; res.att(k,:)=st(10:12)'; res.psi_d(k)=psd;
        res.U(k,:)=U'; res.w(k,:)=st(13:16)'; res.s_pos(k,:)=sp'; res.s_att(k,:)=sa';
        if k<N
            k1=dyn(wc1,vw(:,k),st,ms,Is);
            [pm,vm,am,psm,psdm,psddm]=traj_pt(t+0.5*dt,params);
            s2=st+0.5*dt*k1; [~,wc2]=ctrl_all(mode,s2(1:3)-pm,s2(4:6)-vm,s2,am,[psm;psdm;psddm],ie,cfg,pcfg); k2=dyn(wc2,0.5*(vw(:,k)+vw(:,k+1)),s2,ms,Is);
            s3=st+0.5*dt*k2; [~,wc3]=ctrl_all(mode,s3(1:3)-pm,s3(4:6)-vm,s3,am,[psm;psdm;psddm],ie,cfg,pcfg); k3=dyn(wc3,0.5*(vw(:,k)+vw(:,k+1)),s3,ms,Is);
            [pn,vn,an,psn,psdn,psddn]=traj_pt(t+dt,params);
            s4=st+dt*k3;     [~,wc4]=ctrl_all(mode,s4(1:3)-pn,s4(4:6)-vn,s4,an,[psn;psdn;psddn],ie,cfg,pcfg); k4=dyn(wc4,vw(:,k+1),s4,ms,Is);
            st=st+(dt/6)*(k1+2*k2+2*k3+k4);
            ie=max(min(ie+dt*ep.*(abs(ep)<0.5), 1.5), -1.5);
        end
    end
end

function [pos_req, vel_req, accl_req, psi_req, psi_d, psi_dd] = traj_pt(t, params)
    Z_cruise = 2.0;
    A=params(1); B=params(2); Za=params(3); Tl=params(4); tilt=params(5); vz=params(6); w=2*pi/Tl;
    xf=A*sin(w*t); dxf=A*w*cos(w*t); ddxf=-A*w^2*sin(w*t);
    yf=B*sin(2*w*t); dyf=2*B*w*cos(2*w*t); ddyf=-4*B*w^2*sin(2*w*t);
    zf=xf*sin(tilt)+Za*sin(w*t); dzf=dxf*sin(tilt)+Za*w*cos(w*t); ddzf=ddxf*sin(tilt)-Za*w^2*sin(w*t);
    pos_req=[xf*cos(tilt); yf; Z_cruise+vz*t+zf];
    vel_req=[dxf*cos(tilt); dyf; vz+dzf];
    accl_req=[ddxf*cos(tilt); ddyf; ddzf];
    if numel(params) >= 8 && params(8) > 0.5
        psi_req = 0.6*sin(w*t); psi_d = 0.6*w*cos(w*t); psi_dd = -0.6*w^2*sin(w*t);
    else
        psi_req = 0; psi_d = 0; psi_dd = 0;
    end
end

function [U, wc, att_r, s_pos, s_att] = ctrl_all(mode, err, errd, st, ad, ps_ref, ie, cfg, pcfg)
    if isscalar(ps_ref), psd=ps_ref; psdd=0; psddd=0; else, psd=ps_ref(1); psdd=ps_ref(2); psddd=ps_ref(3); end
    m=1.0; g=9.81; kd_xy=0.1; kd_z=0.2; Ix=8.1e-3; Iy=8.1e-3; Iz=14.2e-3; J=6.0e-5; b=2.98e-6; d=1.14e-7; l=0.225;
    phi=st(10); theta=st(11); psi=st(12); p=st(7); q=st(8); r=st(9); w=st(13:16); w_r=-w(1)+w(2)-w(3)+w(4);
    ct=max(abs(cos(phi)*cos(theta)),0.25)*sign(cos(phi)*cos(theta)+1e-12);
    if strcmp(mode,'smc')
        c1=cfg.c(1); c2=cfg.c(2); c3=cfg.c(3); q1=cfg.q(1); q2=cfg.q(2); q3=cfg.q(3);
        K1=cfg.K(1); K2=cfg.K(2); K3=cfg.K(3); e_xy=cfg.eps(1); e_z=cfg.eps(2); e_a=cfg.eps(3);
        q4=cfg.q_att(1); q5=cfg.q_att(2); q6=cfg.q_att(3);
        if cfg.vcap(1) < 1e4
            t1=tanh((c1/cfg.vcap(1))*err(1)); pe1=cfg.vcap(1)*t1; dpe1=c1*(1-t1^2)*errd(1);
            t2=tanh((c2/cfg.vcap(2))*err(2)); pe2=cfg.vcap(2)*t2; dpe2=c2*(1-t2^2)*errd(2);
            t3=tanh((c3/cfg.vcap(3))*err(3)); pe3=cfg.vcap(3)*t3; dpe3=c3*(1-t3^2)*errd(3);
        else
            pe1=c1*err(1); pe2=c2*err(2); pe3=c3*err(3);
            dpe1=c1*errd(1); dpe2=c2*errd(2); dpe3=c3*errd(3);
        end
        s1=pe1+errd(1); s2=pe2+errd(2); s3=pe3+errd(3); s_pos=[s1;s2;s3];
        if e_xy>0, sw1=tanh(s1/e_xy); sw2=tanh(s2/e_xy); else, sw1=sign(s1); sw2=sign(s2); end
        if e_z>0,  sw3=tanh(s3/e_z);  else, sw3=sign(s3); end
        drag_z=(e_z>0)*(kd_z/m)*errd(3); drag_x=(e_xy>0)*(kd_xy/m)*errd(1); drag_y=(e_xy>0)*(kd_xy/m)*errd(2);
        U1=min(max((m/ct)*(ad(3)+g+drag_z-dpe3-q3*s3-K3*sw3), 2.5), 15.0);
        vx=ad(1)+drag_x-dpe1-q1*s1-K1*sw1;
        vy=ad(2)+drag_y-dpe2-q2*s2-K2*sw2;
        max_lat=(U1/m)*0.60; vm=hypot(vx,vy); if vm>max_lat, vx=vx*(max_lat/vm); vy=vy*(max_lat/vm); end
        phi_req=asin(max(min((m/U1)*(vx*sin(psi)-vy*cos(psi)),0.60),-0.60));
        theta_req=asin(max(min((m/(U1*cos(phi_req)))*(vx*cos(psi)+vy*sin(psi)),0.60),-0.60));
        c4=cfg.c(4); c5=cfg.c(5); c6=cfg.c(6); K4=cfg.K(4); K5=cfg.K(5); K6=cfg.K(6);
        epsi=atan2(sin(psi-psd),cos(psi-psd)); cth=max(cos(theta),0.25); psid=(q*sin(phi)+r*cos(phi))/cth; epsid=psid-psdd;
        s4=c4*(phi-phi_req)+p; s5=c5*(theta-theta_req)+q; s6=c6*epsi+epsid; s_att=[s4;s5;s6];
        if e_a>0, sw4=tanh(s4/e_a); sw5=tanh(s5/e_a); sw6=tanh(s6/e_a); else, sw4=sign(s4); sw5=sign(s5); sw6=sign(s6); end
        U2=Ix*(-((Iy-Iz)/Ix)*q*r+(J*w_r/Ix)*q-c4*p-q4*s4-K4*sw4);
        U3=Iy*(-((Iz-Ix)/Iy)*p*r-(J*w_r/Iy)*p-c5*q-q5*s5-K5*sw5);
        U4=max(min(Iz*(psddd-((Ix-Iy)/Iz)*p*q-c6*epsid-q6*s6-K6*sw6), 0.10), -0.10);
    else
        U1=min(max((m/ct)*(ad(3)+g-pcfg.Kp_z*err(3)-pcfg.Ki_z*ie(3)-pcfg.Kd_z*errd(3)), 3.0), 14.2);
        vx=ad(1)-pcfg.Kp_xy*err(1)-pcfg.Ki_xy*ie(1)-pcfg.Kd_xy*errd(1);
        vy=ad(2)-pcfg.Kp_xy*err(2)-pcfg.Ki_xy*ie(2)-pcfg.Kd_xy*errd(2);
        phi_req=asin(max(min((m/U1)*(vx*sin(psi)-vy*cos(psi)),0.55),-0.55));
        theta_req=asin(max(min((m/(U1*cos(phi_req)))*(vx*cos(psi)+vy*sin(psi)),0.55),-0.55));
        epsi=atan2(sin(psi-psd),cos(psi-psd)); epsid=r-psdd;
        U2=Ix*(-35*(phi-phi_req)-8*p); U3=Iy*(-35*(theta-theta_req)-8*q);
        U4=max(min(Iz*(-15*epsi-5*epsid),0.10),-0.10);
        s_pos=err; s_att=[phi-phi_req; theta-theta_req; epsi];
    end
    att_r=[phi_req; theta_req; psd]; U=[U1;U2;U3;U4];
    wc=[sqrt(max(0,(U1/(4*b))+(U2/(2*sqrt(2)*l*b))-(U3/(2*sqrt(2)*l*b))+(U4/(4*d))));
        sqrt(max(0,(U1/(4*b))-(U2/(2*sqrt(2)*l*b))-(U3/(2*sqrt(2)*l*b))-(U4/(4*d))));
        sqrt(max(0,(U1/(4*b))-(U2/(2*sqrt(2)*l*b))+(U3/(2*sqrt(2)*l*b))+(U4/(4*d))));
        sqrt(max(0,(U1/(4*b))+(U2/(2*sqrt(2)*l*b))+(U3/(2*sqrt(2)*l*b))-(U4/(4*d))))];
end

function sd = dyn(wc, vw, st, ms, Is)
    m=1.0*ms; g=9.81; l=0.225; a=l/sqrt(2); Ix=8.1e-3*Is; Iy=8.1e-3*Is; Iz=14.2e-3*Is; Jr=6.0e-5;
    kf=2.98e-6; km=1.14e-7; tau_m=0.02; wmax=1200; kdx=0.1; kdy=0.1; kdz=0.2; Kax=1e-3; Kay=1e-3; Kaz=2e-3;
    vx=st(4); vy=st(5); vz=st(6); p=st(7); q=st(8); r=st(9); phi=st(10); theta=st(11); psi=st(12);
    w1=st(13); w2=st(14); w3=st(15); w4=st(16);
    w_sat=min(max(wc,0),wmax); w_dot=(w_sat-st(13:16))/tau_m; Wr=-w1+w2-w3+w4; Wr_dot=-w_dot(1)+w_dot(2)-w_dot(3)+w_dot(4);
    sp=sin(phi); cp=cos(phi); st_a=sin(theta); ct=cos(theta); ss=sin(psi); cs=cos(psi);
    R=[cs*ct, cs*st_a*sp-ss*cp, cs*st_a*cp+ss*sp; ss*ct, ss*st_a*sp+cs*cp, ss*st_a*cp-cs*sp; -st_a, ct*sp, ct*cp];
    T=kf*(w1^2+w2^2+w3^2+w4^2); tau_phi=a*kf*(w1^2-w2^2-w3^2+w4^2); tau_theta=a*kf*(-w1^2-w2^2+w3^2+w4^2); tau_psi=km*(w1^2-w2^2+w3^2-w4^2);
    Fd=R*diag([kdx,kdy,kdz])*R'*[vx-vw(1);vy-vw(2);vz-vw(3)];
    vx_d=((cs*st_a*cp+ss*sp)*T-Fd(1))/m; vy_d=((ss*st_a*cp-cs*sp)*T-Fd(2))/m; vz_d=((ct*cp)*T-Fd(3))/m-g;
    p_d=((Iy-Iz)*q*r-Jr*Wr*q+tau_phi-Kax*p)/Ix; q_d=((Iz-Ix)*p*r+Jr*Wr*p+tau_theta-Kay*q)/Iy; r_d=((Ix-Iy)*p*q+tau_psi-Jr*Wr_dot-Kaz*r)/Iz;
    phi_d=p+(q*sp+r*cp)*tan(theta); theta_d=q*cp-r*sp; psi_d=(q*sp+r*cp)/ct;
    sd=[vx;vy;vz;vx_d;vy_d;vz_d;p_d;q_d;r_d;phi_d;theta_d;psi_d;w_dot];
end
