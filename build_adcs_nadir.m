function sim_out = build_adcs_nadir(config)
if nargin < 1
    config = struct();
end
repo_root = fileparts(mfilename('fullpath'));
addpath(fullfile(repo_root, 'src'));
models_dir = fullfile(repo_root, 'models');
if ~exist(models_dir, 'dir')
    mkdir(models_dir);
end

model_name = 'CubeSat_ADCS_Nadir';
sample_time_s = get_opt(config, 'sample_time_s', 0.1);
stop_time_s = get_opt(config, 'stop_time_s', 5000);
inertia_body = get_opt(config, 'inertia_body', diag([0.002, 0.002, 0.002]));
inertia_body_inv = inv(inertia_body);
inertia_wheel = get_opt(config, 'inertia_wheel', diag([1e-5, 1e-5, 1e-5]));
inertia_wheel_inv = inv(inertia_wheel);
kp_gain = get_opt(config, 'kp_gain', 5e-4);
kd_gain = get_opt(config, 'kd_gain', 8e-3);
wheel_torque_limit_nm = get_opt(config, 'wheel_torque_limit_nm', 1e-3);
dipole_limit_am2 = get_opt(config, 'dipole_limit_am2', 0.2);
desat_gain = get_opt(config, 'desat_gain', 2e-3);
field_mag_t = get_opt(config, 'field_mag_t', 40e-6);
mean_motion_rad_s = get_opt(config, 'mean_motion_rad_s', 1.1e-3);
use_relative_damping = get_opt(config, 'use_relative_damping', 1);
initial_quaternion = get_opt(config, 'initial_quaternion', [0.92388; 0.22094; -0.22094; 0.22094]);
initial_quaternion = initial_quaternion(:) / norm(initial_quaternion);
initial_rates_rad_s = get_opt(config, 'initial_rates_rad_s', [0.01; mean_motion_rad_s - 0.01; 0.005]);
initial_wheel_speed_rad_s = get_opt(config, 'initial_wheel_speed_rad_s', [20; -15; 10]);

assignin('base', 'nadir_inertia_body', inertia_body);
assignin('base', 'nadir_inertia_body_inv', inertia_body_inv);
assignin('base', 'nadir_inertia_wheel', inertia_wheel);
assignin('base', 'nadir_inertia_wheel_inv', inertia_wheel_inv);
assignin('base', 'nadir_kp_gain', kp_gain);
assignin('base', 'nadir_kd_gain', kd_gain);
assignin('base', 'nadir_wheel_torque_limit_nm', wheel_torque_limit_nm);
assignin('base', 'nadir_dipole_limit_am2', dipole_limit_am2);
assignin('base', 'nadir_desat_gain', desat_gain);
assignin('base', 'nadir_field_mag_t', field_mag_t);
assignin('base', 'nadir_mean_motion_rad_s', mean_motion_rad_s);
assignin('base', 'nadir_use_relative_damping', use_relative_damping);
assignin('base', 'nadir_initial_quaternion', initial_quaternion);
assignin('base', 'nadir_initial_rates_rad_s', initial_rates_rad_s(:));
assignin('base', 'nadir_initial_wheel_speed_rad_s', initial_wheel_speed_rad_s(:));
assignin('base', 'nadir_sample_time_s', sample_time_s);

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
new_system(model_name);
set_param(model_name, 'SolverType', 'Fixed-step');
set_param(model_name, 'Solver', 'ode4');
set_param(model_name, 'FixedStep', 'nadir_sample_time_s');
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

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Orbital_Magnetic_Field']);
blk_env = sf.find('Path', [model_name '/Orbital_Magnetic_Field'], '-isa', 'Stateflow.EMChart');
blk_env.Script = char(join([
    "function field_body_t = fcn(quaternion_unit, time_s, field_mag_t, mean_motion_rad_s)"
    "    quaternion_unit = quaternion_unit(:);"
    "    field_eci = field_mag_t * [cos(mean_motion_rad_s * time_s); sin(mean_motion_rad_s * time_s); 0.5 * sin(2 * mean_motion_rad_s * time_s)];"
    "    q0 = quaternion_unit(1); q1 = quaternion_unit(2); q2 = quaternion_unit(3); q3 = quaternion_unit(4);"
    "    dcm_body_from_eci = [1 - 2*(q2^2 + q3^2), 2*(q1*q2 + q0*q3), 2*(q1*q3 - q0*q2); 2*(q1*q2 - q0*q3), 1 - 2*(q1^2 + q3^2), 2*(q2*q3 + q0*q1); 2*(q1*q3 + q0*q2), 2*(q2*q3 - q0*q1), 1 - 2*(q1^2 + q2^2)];"
    "    field_body_t = dcm_body_from_eci * field_eci;"
    "end"
], newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Magnetic_Wheel_Desaturation']);
blk_mag = sf.find('Path', [model_name '/Magnetic_Wheel_Desaturation'], '-isa', 'Stateflow.EMChart');
blk_mag.Script = char(join([
    "function [magnetic_torque_nm, dipole_cmd_am2] = fcn(field_body_t, wheel_speed_rad_s, inertia_wheel, desat_gain, dipole_limit_am2)"
    "    field_body_t = field_body_t(:);"
    "    wheel_speed_rad_s = wheel_speed_rad_s(:);"
    "    wheel_momentum_nms = inertia_wheel * wheel_speed_rad_s;"
    "    b_sq = dot(field_body_t, field_body_t);"
    "    if b_sq < 1e-18"
    "        dipole_raw = zeros(3, 1);"
    "    else"
    "        dipole_raw = (desat_gain / b_sq) * cross(wheel_momentum_nms, field_body_t);"
    "    end"
    "    dipole_cmd_am2 = zeros(3, 1);"
    "    for idx = 1:3"
    "        dipole_cmd_am2(idx) = max(min(dipole_raw(idx), dipole_limit_am2), -dipole_limit_am2);"
    "    end"
    "    magnetic_torque_nm = cross(dipole_cmd_am2, field_body_t);"
    "end"
], newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Reaction_Wheel_Nadir_Controller']);
blk_rw = sf.find('Path', [model_name '/Reaction_Wheel_Nadir_Controller'], '-isa', 'Stateflow.EMChart');
blk_rw.Script = char(join([
    "function [wheel_torque_nm, pointing_error_deg] = fcn(quaternion_unit, angular_rate_rad_s, wheel_speed_rad_s, time_s, mean_motion_rad_s, kp_gain, kd_gain, wheel_torque_limit_nm, use_relative_damping, inertia_body, inertia_wheel)"
    "    quaternion_unit = quaternion_unit(:);"
    "    angular_rate_rad_s = angular_rate_rad_s(:);"
    "    wheel_speed_rad_s = wheel_speed_rad_s(:);"
    "    pitch_angle_rad = mean_motion_rad_s * time_s;"
    "    q_target = [cos(0.5 * pitch_angle_rad); 0; sin(0.5 * pitch_angle_rad); 0];"
    "    qt_c = [q_target(1); -q_target(2); -q_target(3); -q_target(4)];"
    "    q_err = [qt_c(1)*quaternion_unit(1) - qt_c(2)*quaternion_unit(2) - qt_c(3)*quaternion_unit(3) - qt_c(4)*quaternion_unit(4);"
    "             qt_c(1)*quaternion_unit(2) + qt_c(2)*quaternion_unit(1) + qt_c(3)*quaternion_unit(4) - qt_c(4)*quaternion_unit(3);"
    "             qt_c(1)*quaternion_unit(3) - qt_c(2)*quaternion_unit(4) + qt_c(3)*quaternion_unit(1) + qt_c(4)*quaternion_unit(2);"
    "             qt_c(1)*quaternion_unit(4) + qt_c(2)*quaternion_unit(3) - qt_c(3)*quaternion_unit(2) + qt_c(4)*quaternion_unit(1)];"
    "    if q_err(1) < 0"
    "        q_err = -q_err;"
    "    end"
    "    pointing_error_deg = 2 * acosd(min(1, max(-1, q_err(1))));"
    "    q0 = q_err(1); q1 = q_err(2); q2 = q_err(3); q3 = q_err(4);"
    "    dcm_body_from_target = [1 - 2*(q2^2 + q3^2), 2*(q1*q2 + q0*q3), 2*(q1*q3 - q0*q2); 2*(q1*q2 - q0*q3), 1 - 2*(q1^2 + q3^2), 2*(q2*q3 + q0*q1); 2*(q1*q3 + q0*q2), 2*(q2*q3 - q0*q1), 1 - 2*(q1^2 + q2^2)];"
    "    w_target_body = dcm_body_from_target * [0; mean_motion_rad_s; 0];"
    "    if use_relative_damping > 0.5"
    "        w_error = angular_rate_rad_s - w_target_body;"
    "        gyro_ff = cross(angular_rate_rad_s, inertia_body * angular_rate_rad_s + inertia_wheel * wheel_speed_rad_s);"
    "    else"
    "        w_error = angular_rate_rad_s;"
    "        gyro_ff = zeros(3, 1);"
    "    end"
    "    body_torque_cmd = -kp_gain * q_err(2:4) - kd_gain * w_error + gyro_ff;"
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
    "function [quaternion_dot, angular_accel_rad_s2, wheel_accel_rad_s2] = fcn(quaternion_unit, angular_rate_rad_s, wheel_speed_rad_s, wheel_torque_nm, magnetic_torque_nm, inertia_body, inertia_body_inv, inertia_wheel, inertia_wheel_inv)"
    "    quaternion_unit = quaternion_unit(:);"
    "    angular_rate_rad_s = angular_rate_rad_s(:);"
    "    wheel_speed_rad_s = wheel_speed_rad_s(:);"
    "    wheel_torque_nm = wheel_torque_nm(:);"
    "    magnetic_torque_nm = magnetic_torque_nm(:);"
    "    q0 = quaternion_unit(1); q1 = quaternion_unit(2); q2 = quaternion_unit(3); q3 = quaternion_unit(4);"
    "    wx = angular_rate_rad_s(1); wy = angular_rate_rad_s(2); wz = angular_rate_rad_s(3);"
    "    quaternion_dot = 0.5 * [-q1*wx - q2*wy - q3*wz; q0*wx - q3*wy + q2*wz; q3*wx + q0*wy - q1*wz; -q2*wx + q1*wy + q0*wz];"
    "    total_momentum = inertia_body * angular_rate_rad_s + inertia_wheel * wheel_speed_rad_s;"
    "    angular_accel_rad_s2 = inertia_body_inv * (-wheel_torque_nm + magnetic_torque_nm - cross(angular_rate_rad_s, total_momentum));"
    "    wheel_accel_rad_s2 = inertia_wheel_inv * wheel_torque_nm;"
    "end"
], newline));

add_block('simulink/Continuous/Integrator', [model_name '/Quaternion_Integrator']);
set_param([model_name '/Quaternion_Integrator'], 'InitialCondition', 'nadir_initial_quaternion');
add_block('simulink/Continuous/Integrator', [model_name '/Angular_Rate_Integrator']);
set_param([model_name '/Angular_Rate_Integrator'], 'InitialCondition', 'nadir_initial_rates_rad_s');
add_block('simulink/Continuous/Integrator', [model_name '/Wheel_Speed_Integrator']);
set_param([model_name '/Wheel_Speed_Integrator'], 'InitialCondition', 'nadir_initial_wheel_speed_rad_s');
add_block('simulink/Sources/Clock', [model_name '/Simulation_Time_s']);

const_specs = {
    'Field_Mag_T', 'nadir_field_mag_t';
    'Mean_Motion_rad_s', 'nadir_mean_motion_rad_s';
    'Inertia_Body_kg_m2', 'nadir_inertia_body';
    'Inertia_Body_Inv', 'nadir_inertia_body_inv';
    'Inertia_Wheel_kg_m2', 'nadir_inertia_wheel';
    'Inertia_Wheel_Inv', 'nadir_inertia_wheel_inv';
    'Kp_Gain', 'nadir_kp_gain';
    'Kd_Gain', 'nadir_kd_gain';
    'Wheel_Torque_Limit_Nm', 'nadir_wheel_torque_limit_nm';
    'Desat_Gain', 'nadir_desat_gain';
    'Dipole_Limit_Am2', 'nadir_dipole_limit_am2';
    'Use_Relative_Damping', 'nadir_use_relative_damping'
};
for idx = 1:size(const_specs, 1)
    add_block('simulink/Sources/Constant', [model_name '/' const_specs{idx, 1}]);
    set_param([model_name '/' const_specs{idx, 1}], 'Value', const_specs{idx, 2});
end

log_specs = {
    'Log_Quaternion', 'Q_Log';
    'Log_Angular_Rate', 'W_Log';
    'Log_Wheel_Speed', 'Om_Log';
    'Log_Pointing_Error_Deg', 'Err_Deg_Log'
};
for idx = 1:size(log_specs, 1)
    add_block('simulink/Sinks/To Workspace', [model_name '/' log_specs{idx, 1}]);
    set_param([model_name '/' log_specs{idx, 1}], 'VariableName', log_specs{idx, 2}, 'SaveFormat', 'Array', 'SampleTime', '-1');
end

set_sf_sizes(blk_norm, {'quaternion_raw', 'quaternion_unit'}, {'[4 1]', '[4 1]'});
set_sf_sizes(blk_env, {'quaternion_unit', 'time_s', 'field_mag_t', 'mean_motion_rad_s', 'field_body_t'}, {'[4 1]', '[1 1]', '[1 1]', '[1 1]', '[3 1]'});
set_sf_sizes(blk_mag, {'field_body_t', 'wheel_speed_rad_s', 'inertia_wheel', 'desat_gain', 'dipole_limit_am2', 'magnetic_torque_nm', 'dipole_cmd_am2'}, {'[3 1]', '[3 1]', '[3 3]', '[1 1]', '[1 1]', '[3 1]', '[3 1]'});
set_sf_sizes(blk_rw, {'quaternion_unit', 'angular_rate_rad_s', 'wheel_speed_rad_s', 'time_s', 'mean_motion_rad_s', 'kp_gain', 'kd_gain', 'wheel_torque_limit_nm', 'use_relative_damping', 'inertia_body', 'inertia_wheel', 'wheel_torque_nm', 'pointing_error_deg'}, {'[4 1]', '[3 1]', '[3 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[3 3]', '[3 3]', '[3 1]', '[1 1]'});
set_sf_sizes(blk_dyn, {'quaternion_unit', 'angular_rate_rad_s', 'wheel_speed_rad_s', 'wheel_torque_nm', 'magnetic_torque_nm', 'inertia_body', 'inertia_body_inv', 'inertia_wheel', 'inertia_wheel_inv', 'quaternion_dot', 'angular_accel_rad_s2', 'wheel_accel_rad_s2'}, {'[4 1]', '[3 1]', '[3 1]', '[3 1]', '[3 1]', '[3 3]', '[3 3]', '[3 3]', '[3 3]', '[4 1]', '[3 1]', '[3 1]'});

add_line(model_name, 'Quaternion_Integrator/1', 'Quaternion_Normalizer/1');
add_line(model_name, 'Quaternion_Normalizer/1', 'Orbital_Magnetic_Field/1');
add_line(model_name, 'Simulation_Time_s/1', 'Orbital_Magnetic_Field/2');
add_line(model_name, 'Field_Mag_T/1', 'Orbital_Magnetic_Field/3');
add_line(model_name, 'Mean_Motion_rad_s/1', 'Orbital_Magnetic_Field/4');

add_line(model_name, 'Quaternion_Normalizer/1', 'Reaction_Wheel_Nadir_Controller/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Reaction_Wheel_Nadir_Controller/2');
add_line(model_name, 'Wheel_Speed_Integrator/1', 'Reaction_Wheel_Nadir_Controller/3');
add_line(model_name, 'Simulation_Time_s/1', 'Reaction_Wheel_Nadir_Controller/4');
add_line(model_name, 'Mean_Motion_rad_s/1', 'Reaction_Wheel_Nadir_Controller/5');
add_line(model_name, 'Kp_Gain/1', 'Reaction_Wheel_Nadir_Controller/6');
add_line(model_name, 'Kd_Gain/1', 'Reaction_Wheel_Nadir_Controller/7');
add_line(model_name, 'Wheel_Torque_Limit_Nm/1', 'Reaction_Wheel_Nadir_Controller/8');
add_line(model_name, 'Use_Relative_Damping/1', 'Reaction_Wheel_Nadir_Controller/9');
add_line(model_name, 'Inertia_Body_kg_m2/1', 'Reaction_Wheel_Nadir_Controller/10');
add_line(model_name, 'Inertia_Wheel_kg_m2/1', 'Reaction_Wheel_Nadir_Controller/11');

add_line(model_name, 'Orbital_Magnetic_Field/1', 'Magnetic_Wheel_Desaturation/1');
add_line(model_name, 'Wheel_Speed_Integrator/1', 'Magnetic_Wheel_Desaturation/2');
add_line(model_name, 'Inertia_Wheel_kg_m2/1', 'Magnetic_Wheel_Desaturation/3');
add_line(model_name, 'Desat_Gain/1', 'Magnetic_Wheel_Desaturation/4');
add_line(model_name, 'Dipole_Limit_Am2/1', 'Magnetic_Wheel_Desaturation/5');

add_line(model_name, 'Quaternion_Normalizer/1', 'Spacecraft_Wheel_Dynamics/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Spacecraft_Wheel_Dynamics/2');
add_line(model_name, 'Wheel_Speed_Integrator/1', 'Spacecraft_Wheel_Dynamics/3');
add_line(model_name, 'Reaction_Wheel_Nadir_Controller/1', 'Spacecraft_Wheel_Dynamics/4');
add_line(model_name, 'Magnetic_Wheel_Desaturation/1', 'Spacecraft_Wheel_Dynamics/5');
add_line(model_name, 'Inertia_Body_kg_m2/1', 'Spacecraft_Wheel_Dynamics/6');
add_line(model_name, 'Inertia_Body_Inv/1', 'Spacecraft_Wheel_Dynamics/7');
add_line(model_name, 'Inertia_Wheel_kg_m2/1', 'Spacecraft_Wheel_Dynamics/8');
add_line(model_name, 'Inertia_Wheel_Inv/1', 'Spacecraft_Wheel_Dynamics/9');

add_line(model_name, 'Spacecraft_Wheel_Dynamics/1', 'Quaternion_Integrator/1');
add_line(model_name, 'Spacecraft_Wheel_Dynamics/2', 'Angular_Rate_Integrator/1');
add_line(model_name, 'Spacecraft_Wheel_Dynamics/3', 'Wheel_Speed_Integrator/1');

add_line(model_name, 'Quaternion_Normalizer/1', 'Log_Quaternion/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Log_Angular_Rate/1');
add_line(model_name, 'Wheel_Speed_Integrator/1', 'Log_Wheel_Speed/1');
add_line(model_name, 'Reaction_Wheel_Nadir_Controller/2', 'Log_Pointing_Error_Deg/1');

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
