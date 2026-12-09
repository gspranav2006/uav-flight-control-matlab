function run_trajectory(traj_id, p0, psi0_deg)
% RUN_TRAJECTORY Run a multi-loop 3D trajectory in test1_standalone.slx
% Usage:
%   run_trajectory(1)                     % 4.5-Loop Serpentine Slalom Climb
%   run_trajectory(2)                     % 5.3-Loop 3D Cylindrical Helix (tangent yaw)
%   run_trajectory(3)                     % 4.8-Loop Conical Descending Tornado
%   run_trajectory(4)                     % 4-Lap Ascending Tilted Figure-8
%   run_trajectory(2, [1.2; -0.9; 2.0], 135) % Custom initial [x0;y0;z0] (m) and heading psi0 (deg)
%   run_trajectory()                      % Interactive menu

    if nargin < 1 || isempty(traj_id)
        fprintf('\n=== SELECT MULTI-LOOP TRAJECTORY ===\n');
        fprintf('1: 4.5-Loop 3D Serpentine Slalom Climb\n');
        fprintf('2: 5.3-Loop 3D Cylindrical Helix (Tangent Heading)\n');
        fprintf('3: 4.8-Loop Conical Descending Tornado Spiral\n');
        fprintf('4: 4-Lap Ascending Tilted 3D Figure-8\n');
        traj_id = input('Enter trajectory number [1-4]: ');
    end

    smc_dir = fileparts(mfilename('fullpath'));
    if ~isempty(smc_dir), addpath(smc_dir); end
    model_name = 'test1_standalone';
    if ~bdIsLoaded(model_name)
        load_system(fullfile(smc_dir, [model_name, '.slx']));
    end

    switch traj_id
        case 1
            name = '4.5-Loop 3D Serpentine Slalom Climb';
            param_str = '[0.55, 0.785, 0.16, 2.5, 1.8, 0.80, 0.0, 1.0]';
            stop_time = '36.0';
            def_p0 = [-0.8; -0.7; 2.0]; def_psi0 = -110;
        case 2
            name = '5.3-Loop 3D Cylindrical Helix';
            param_str = '[2.2, 0.924, 0.18, 2.5, 0, 0, 0.0, 1.0]';
            stop_time = '36.0';
            def_p0 = [1.2; -0.9; 2.0]; def_psi0 = 135;
        case 3
            name = '4.8-Loop Conical Descending Tornado';
            param_str = '[3.2, 0.75, 9.0, 2.0, 36.0, 0.84, 0.0, 1.0]';
            stop_time = '36.0';
            def_p0 = [2.3; -0.6; 8.4]; def_psi0 = -90;
        case 4
            name = '4-Lap Ascending Tilted 3D Figure-8';
            param_str = '[2.5, 1.55, 0.45, 9.0, 0.22, 0.17, 0.0, 1.0]';
            stop_time = '36.0';
            def_p0 = [0.7; 0.6; 1.5]; def_psi0 = 165;
        otherwise
            error('Invalid trajectory ID. Choose 1, 2, 3, or 4.');
    end

    if nargin < 2 || isempty(p0), p0 = def_p0; end
    if nargin < 3 || isempty(psi0_deg), psi0_deg = def_psi0; end

    w_hover = sqrt(9.81 / (4 * 2.98e-6));
    if p0(3) > 0.05, w0 = w_hover; else, w0 = 0; end
    ic_str = sprintf('[%g; %g; %g; 0;0;0; 0;0;0; 0;0; %g; %g;%g;%g;%g]', ...
        p0(1), p0(2), p0(3), psi0_deg * pi / 180, w0, w0, w0, w0);

    fprintf('\n>>> Configuring "%s" (Type %d)\n', name, traj_id);
    fprintf('    Initial Condition: p0 = [%.2f, %.2f, %.2f] m, heading psi0 = %.1f deg\n', ...
        p0(1), p0(2), p0(3), psi0_deg);
    set_param([model_name, '/traj type'], 'Value', num2str(traj_id));
    set_param([model_name, '/param'], 'Value', param_str);
    set_param([model_name, '/Integrator'], 'InitialCondition', ic_str);
    set_param(model_name, 'StopTime', stop_time);

    fprintf('>>> Running Simulink simulation ...\n');
    out = sim(model_name);
    assignin('base', 'out', out);
    assignin('base', 'traj_name', name);

    fprintf('>>> Generating multi-loop visualization ...\n');
    plot_trajectory;
end
