function sim_out = build_rwa_pointing(config)
if nargin < 1
    config = struct();
end
repo_root = fileparts(mfilename('fullpath'));
models_dir = fullfile(repo_root, 'models');
if ~exist(models_dir, 'dir')
    mkdir(models_dir);
end

model_name = 'CubeSat_RWA_Simple';
sample_time_s = get_opt(config, 'sample_time_s', 0.01);
stop_time_s = get_opt(config, 'stop_time_s', 100);
inertia_body = get_opt(config, 'inertia_body', diag([0.002, 0.002, 0.002]));
inertia_body_inv = inv(inertia_body);
inertia_wheel = get_opt(config, 'inertia_wheel', diag([1e-5, 1e-5, 1e-5]));
inertia_wheel_inv = inv(inertia_wheel);
kp_gain = get_opt(config, 'kp_gain', 3.2e-4);
kd_gain = get_opt(config, 'kd_gain', 2.88e-3);
wheel_torque_limit_nm = get_opt(config, 'wheel_torque_limit_nm', 1e-3);
initial_quaternion = get_opt(config, 'initial_quaternion', [0; 1; 0; 0]);
initial_quaternion = initial_quaternion(:) / norm(initial_quaternion);
initial_rates_rad_s = get_opt(config, 'initial_rates_rad_s', [0.1; -0.1; 0.05]);
initial_wheel_speed_rad_s = get_opt(config, 'initial_wheel_speed_rad_s', [0; 0; 0]);

assignin('base', 'rwa_inertia_body', inertia_body);
assignin('base', 'rwa_inertia_body_inv', inertia_body_inv);
assignin('base', 'rwa_inertia_wheel', inertia_wheel);
assignin('base', 'rwa_inertia_wheel_inv', inertia_wheel_inv);
assignin('base', 'rwa_kp_gain', kp_gain);
assignin('base', 'rwa_kd_gain', kd_gain);
assignin('base', 'rwa_wheel_torque_limit_nm', wheel_torque_limit_nm);
assignin('base', 'rwa_initial_quaternion', initial_quaternion);
assignin('base', 'rwa_initial_rates_rad_s', initial_rates_rad_s(:));
assignin('base', 'rwa_initial_wheel_speed_rad_s', initial_wheel_speed_rad_s(:));
assignin('base', 'rwa_sample_time_s', sample_time_s);

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
new_system(model_name);
set_param(model_name, 'SolverType', 'Fixed-step');
set_param(model_name, 'Solver', 'ode4');
set_param(model_name, 'FixedStep', 'rwa_sample_time_s');
set_param(model_name, 'StopTime', num2str(stop_time_s));
set_param(model_name, 'ReturnWorkspaceOutputs', 'on');

sf = sfroot;

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Quaternion_Normalizer']);
blk_norm = sf.find('Path', [model_name '/Quaternion_Normalizer'], '-isa', 'Stateflow.EMChart');
blk_norm.Script = char(join([
    "function quaternion_unit = fcn(quaternion_raw)"
    "    quaternion_raw = quaternion_raw(:);"
    "    q_norm = norm(quaternion_raw);"
    "    if q_norm < 1e-12"
    "        quaternion_unit = [1; 0; 0; 0];"
    "    else"
    "        quaternion_unit = quaternion_raw / q_norm;"
    "    end"
    "end"
], newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Reaction_Wheel_PD_Controller']);
blk_ctrl = sf.find('Path', [model_name '/Reaction_Wheel_PD_Controller'], '-isa', 'Stateflow.EMChart');
blk_ctrl.Script = char(join([
    "function wheel_torque_nm = fcn(quaternion_unit, angular_rate_rad_s, kp_gain, kd_gain, wheel_torque_limit_nm)"
    "    quaternion_unit = quaternion_unit(:);"
    "    angular_rate_rad_s = angular_rate_rad_s(:);"
    "    q_err = quaternion_unit;"
    "    if q_err(1) < 0"
    "        q_err = -q_err;"
    "    end"
    "    body_torque_cmd = -kp_gain * q_err(2:4) - kd_gain * angular_rate_rad_s;"
    "    wheel_torque_raw = -body_torque_cmd;"
    "    wheel_torque_nm = zeros(3, 1);"
    "    for idx = 1:3"
    "        wheel_torque_nm(idx) = max(min(wheel_torque_raw(idx), wheel_torque_limit_nm), -wheel_torque_limit_nm);"
    "    end"
    "end"
], newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Spacecraft_Wheel_Dynamics']);
blk_dyn = sf.find('Path', [model_name '/Spacecraft_Wheel_Dynamics'], '-isa', 'Stateflow.EMChart');
blk_dyn.Script = char(join([
    "function [quaternion_dot, angular_accel_rad_s2, wheel_accel_rad_s2] = fcn(quaternion_unit, angular_rate_rad_s, wheel_speed_rad_s, wheel_torque_nm, inertia_body, inertia_body_inv, inertia_wheel, inertia_wheel_inv)"
    "    quaternion_unit = quaternion_unit(:);"
    "    angular_rate_rad_s = angular_rate_rad_s(:);"
    "    wheel_speed_rad_s = wheel_speed_rad_s(:);"
    "    wheel_torque_nm = wheel_torque_nm(:);"
    "    q0 = quaternion_unit(1); q1 = quaternion_unit(2); q2 = quaternion_unit(3); q3 = quaternion_unit(4);"
    "    wx = angular_rate_rad_s(1); wy = angular_rate_rad_s(2); wz = angular_rate_rad_s(3);"
    "    quaternion_dot = 0.5 * [-q1*wx - q2*wy - q3*wz; q0*wx - q3*wy + q2*wz; q3*wx + q0*wy - q1*wz; -q2*wx + q1*wy + q0*wz];"
    "    total_momentum = inertia_body * angular_rate_rad_s + inertia_wheel * wheel_speed_rad_s;"
    "    angular_accel_rad_s2 = inertia_body_inv * (-wheel_torque_nm - cross(angular_rate_rad_s, total_momentum));"
    "    wheel_accel_rad_s2 = inertia_wheel_inv * wheel_torque_nm;"
    "end"
], newline));

add_block('simulink/Continuous/Integrator', [model_name '/Quaternion_Integrator']);
set_param([model_name '/Quaternion_Integrator'], 'InitialCondition', 'rwa_initial_quaternion');
add_block('simulink/Continuous/Integrator', [model_name '/Angular_Rate_Integrator']);
set_param([model_name '/Angular_Rate_Integrator'], 'InitialCondition', 'rwa_initial_rates_rad_s');
add_block('simulink/Continuous/Integrator', [model_name '/Wheel_Speed_Integrator']);
set_param([model_name '/Wheel_Speed_Integrator'], 'InitialCondition', 'rwa_initial_wheel_speed_rad_s');

const_specs = {
    'Kp_Gain', 'rwa_kp_gain';
    'Kd_Gain', 'rwa_kd_gain';
    'Wheel_Torque_Limit_Nm', 'rwa_wheel_torque_limit_nm';
    'Inertia_Body_kg_m2', 'rwa_inertia_body';
    'Inertia_Body_Inv', 'rwa_inertia_body_inv';
    'Inertia_Wheel_kg_m2', 'rwa_inertia_wheel';
    'Inertia_Wheel_Inv', 'rwa_inertia_wheel_inv'
};
for idx = 1:size(const_specs, 1)
    add_block('simulink/Sources/Constant', [model_name '/' const_specs{idx, 1}]);
    set_param([model_name '/' const_specs{idx, 1}], 'Value', const_specs{idx, 2});
end

log_specs = {
    'Log_Quaternion', 'Q_Log';
    'Log_Angular_Rate', 'W_Log';
    'Log_Wheel_Speed', 'Om_Log'
};
for idx = 1:size(log_specs, 1)
    add_block('simulink/Sinks/To Workspace', [model_name '/' log_specs{idx, 1}]);
    set_param([model_name '/' log_specs{idx, 1}], 'VariableName', log_specs{idx, 2}, 'SaveFormat', 'Array', 'SampleTime', '-1');
end

set_sf_sizes(blk_norm, {'quaternion_raw', 'quaternion_unit'}, {'[4 1]', '[4 1]'});
set_sf_sizes(blk_ctrl, {'quaternion_unit', 'angular_rate_rad_s', 'kp_gain', 'kd_gain', 'wheel_torque_limit_nm', 'wheel_torque_nm'}, {'[4 1]', '[3 1]', '[1 1]', '[1 1]', '[1 1]', '[3 1]'});
set_sf_sizes(blk_dyn, {'quaternion_unit', 'angular_rate_rad_s', 'wheel_speed_rad_s', 'wheel_torque_nm', 'inertia_body', 'inertia_body_inv', 'inertia_wheel', 'inertia_wheel_inv', 'quaternion_dot', 'angular_accel_rad_s2', 'wheel_accel_rad_s2'}, {'[4 1]', '[3 1]', '[3 1]', '[3 1]', '[3 3]', '[3 3]', '[3 3]', '[3 3]', '[4 1]', '[3 1]', '[3 1]'});

add_line(model_name, 'Quaternion_Integrator/1', 'Quaternion_Normalizer/1');
add_line(model_name, 'Quaternion_Normalizer/1', 'Reaction_Wheel_PD_Controller/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Reaction_Wheel_PD_Controller/2');
add_line(model_name, 'Kp_Gain/1', 'Reaction_Wheel_PD_Controller/3');
add_line(model_name, 'Kd_Gain/1', 'Reaction_Wheel_PD_Controller/4');
add_line(model_name, 'Wheel_Torque_Limit_Nm/1', 'Reaction_Wheel_PD_Controller/5');

add_line(model_name, 'Quaternion_Normalizer/1', 'Spacecraft_Wheel_Dynamics/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Spacecraft_Wheel_Dynamics/2');
add_line(model_name, 'Wheel_Speed_Integrator/1', 'Spacecraft_Wheel_Dynamics/3');
add_line(model_name, 'Reaction_Wheel_PD_Controller/1', 'Spacecraft_Wheel_Dynamics/4');
add_line(model_name, 'Inertia_Body_kg_m2/1', 'Spacecraft_Wheel_Dynamics/5');
add_line(model_name, 'Inertia_Body_Inv/1', 'Spacecraft_Wheel_Dynamics/6');
add_line(model_name, 'Inertia_Wheel_kg_m2/1', 'Spacecraft_Wheel_Dynamics/7');
add_line(model_name, 'Inertia_Wheel_Inv/1', 'Spacecraft_Wheel_Dynamics/8');

add_line(model_name, 'Spacecraft_Wheel_Dynamics/1', 'Quaternion_Integrator/1');
add_line(model_name, 'Spacecraft_Wheel_Dynamics/2', 'Angular_Rate_Integrator/1');
add_line(model_name, 'Spacecraft_Wheel_Dynamics/3', 'Wheel_Speed_Integrator/1');

add_line(model_name, 'Quaternion_Normalizer/1', 'Log_Quaternion/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Log_Angular_Rate/1');
add_line(model_name, 'Wheel_Speed_Integrator/1', 'Log_Wheel_Speed/1');

Simulink.BlockDiagram.arrangeSystem(model_name);
save_system(model_name, fullfile(models_dir, [model_name '.slx']));
sim_out = sim(model_name);
close_system(model_name, 0);
end

function val = get_opt(s, field_name, default_val)
if isfield(s, field_name)
    val = s.(field_name);
else
    val = default_val;
end
end

function set_sf_sizes(chart_obj, names, sizes)
for idx = 1:numel(names)
    d = chart_obj.find('-isa', 'Stateflow.Data', 'Name', names{idx});
    if ~isempty(d)
        d.Props.Array.Size = sizes{idx};
    end
end
end
