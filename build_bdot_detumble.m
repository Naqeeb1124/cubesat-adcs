function sim_out = build_bdot_detumble(config)
if nargin < 1
    config = struct();
end
repo_root = fileparts(mfilename('fullpath'));
addpath(fullfile(repo_root, 'src'));
models_dir = fullfile(repo_root, 'models');
if ~exist(models_dir, 'dir')
    mkdir(models_dir);
end

model_name = 'CubeSat_Bdot_Detumble';
sample_time_s = get_opt(config, 'sample_time_s', 0.2);
stop_time_s = get_opt(config, 'stop_time_s', 5400);
inertia_body = get_opt(config, 'inertia_body', diag([0.002, 0.002, 0.002]));
inertia_body_inv = inv(inertia_body);
initial_quaternion = get_opt(config, 'initial_quaternion', [1; 0; 0; 0]);
initial_quaternion = initial_quaternion(:) / norm(initial_quaternion);
initial_rates_rad_s = get_opt(config, 'initial_rates_rad_s', [0.5; -0.5; 0.2]);
dipole_limit_am2 = get_opt(config, 'dipole_limit_am2', 0.2);
altitude_m = get_opt(config, 'altitude_m', 500e3);
inclination_rad = deg2rad(get_opt(config, 'inclination_deg', 51.6));
raan_rad = deg2rad(get_opt(config, 'raan_deg', 0));
arg_lat_init_rad = deg2rad(get_opt(config, 'arg_lat_init_deg', 0));
use_fixed_field = get_opt(config, 'use_fixed_field', 0);
fixed_field_eci = get_opt(config, 'fixed_field_eci', [2e-5; 0; 4e-5]);

mu_earth = 3.986004418e14;
radius_earth = 6371e3;
orbit_radius_m = radius_earth + altitude_m;
mean_motion_rad_s = sqrt(mu_earth / (orbit_radius_m ^ 3));
dipole_tilt_rad = deg2rad(11.5);
earth_rot_rate_rad_s = 7.2921159e-5;
dipole_moment_t_m3 = 3.12e-5 * (radius_earth ^ 3);

t_grid = linspace(0, 2 * pi / mean_motion_rad_s, 360);
b_sq_vals = zeros(size(t_grid));
for idx = 1:numel(t_grid)
    b_vec = tilted_dipole_field_eci(t_grid(idx), orbit_radius_m, mean_motion_rad_s, inclination_rad, raan_rad, arg_lat_init_rad, dipole_tilt_rad, earth_rot_rate_rad_s, dipole_moment_t_m3);
    b_sq_vals(idx) = dot(b_vec, b_vec);
end
field_rms_sq = mean(b_sq_vals);
j_min = min(eig(inertia_body));
default_gain = avanzini_giulietti_gain(mean_motion_rad_s, inclination_rad, j_min, field_rms_sq);
bcross_gain = get_opt(config, 'bcross_gain', default_gain);

assignin('base', 'bdot_inertia_body', inertia_body);
assignin('base', 'bdot_inertia_body_inv', inertia_body_inv);
assignin('base', 'bdot_initial_quaternion', initial_quaternion);
assignin('base', 'bdot_initial_rates_rad_s', initial_rates_rad_s(:));
assignin('base', 'bdot_gain', bcross_gain);
assignin('base', 'bdot_dipole_limit_am2', dipole_limit_am2);
assignin('base', 'bdot_orbit_radius_m', orbit_radius_m);
assignin('base', 'bdot_mean_motion_rad_s', mean_motion_rad_s);
assignin('base', 'bdot_inclination_rad', inclination_rad);
assignin('base', 'bdot_raan_rad', raan_rad);
assignin('base', 'bdot_arg_lat_init_rad', arg_lat_init_rad);
assignin('base', 'bdot_dipole_tilt_rad', dipole_tilt_rad);
assignin('base', 'bdot_earth_rot_rate_rad_s', earth_rot_rate_rad_s);
assignin('base', 'bdot_dipole_moment_t_m3', dipole_moment_t_m3);
assignin('base', 'bdot_use_fixed_field', use_fixed_field);
assignin('base', 'bdot_fixed_field_eci', fixed_field_eci(:));
assignin('base', 'bdot_sample_time_s', sample_time_s);

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
new_system(model_name);
set_param(model_name, 'SolverType', 'Fixed-step');
set_param(model_name, 'Solver', 'ode4');
set_param(model_name, 'FixedStep', 'bdot_sample_time_s');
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

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Geomagnetic_Field_Model']);
blk_field = sf.find('Path', [model_name '/Geomagnetic_Field_Model'], '-isa', 'Stateflow.EMChart');
blk_field.Script = char(join([
    "function [field_body_t, field_eci_t] = fcn(time_s, quaternion_unit, orbit_radius_m, mean_motion_rad_s, inclination_rad, raan_rad, arg_lat_init_rad, dipole_tilt_rad, earth_rot_rate_rad_s, dipole_moment_t_m3, use_fixed_field, fixed_field_eci)"
    "    quaternion_unit = quaternion_unit(:);"
    "    if use_fixed_field > 0.5"
    "        field_eci_t = fixed_field_eci(:);"
    "    else"
    "        arg_lat = arg_lat_init_rad + mean_motion_rad_s * time_s;"
    "        cos_u = cos(arg_lat);"
    "        sin_u = sin(arg_lat);"
    "        cos_raan = cos(raan_rad);"
    "        sin_raan = sin(raan_rad);"
    "        cos_inc = cos(inclination_rad);"
    "        sin_inc = sin(inclination_rad);"
    "        pos_unit_eci = [cos_raan * cos_u - sin_raan * sin_u * cos_inc; sin_raan * cos_u + cos_raan * sin_u * cos_inc; sin_u * sin_inc];"
    "        gmst = earth_rot_rate_rad_s * time_s;"
    "        dipole_axis = [sin(dipole_tilt_rad) * cos(gmst); sin(dipole_tilt_rad) * sin(gmst); cos(dipole_tilt_rad)];"
    "        field_eci_t = (dipole_moment_t_m3 / (orbit_radius_m ^ 3)) * (3 * dot(dipole_axis, pos_unit_eci) * pos_unit_eci - dipole_axis);"
    "    end"
    "    q0 = quaternion_unit(1); q1 = quaternion_unit(2); q2 = quaternion_unit(3); q3 = quaternion_unit(4);"
    "    dcm_body_from_eci = [1 - 2*(q2^2 + q3^2), 2*(q1*q2 + q0*q3), 2*(q1*q3 - q0*q2); 2*(q1*q2 - q0*q3), 1 - 2*(q1^2 + q3^2), 2*(q2*q3 + q0*q1); 2*(q1*q3 + q0*q2), 2*(q2*q3 - q0*q1), 1 - 2*(q1^2 + q2^2)];"
    "    field_body_t = dcm_body_from_eci * field_eci_t;"
    "end"
], newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Bcross_Detumble_Controller']);
blk_ctrl = sf.find('Path', [model_name '/Bcross_Detumble_Controller'], '-isa', 'Stateflow.EMChart');
blk_ctrl.Script = char(join([
    "function [magnetic_torque_nm, dipole_cmd_am2] = fcn(field_body_t, angular_rate_rad_s, k_gain, dipole_limit_am2)"
    "    field_body_t = field_body_t(:);"
    "    angular_rate_rad_s = angular_rate_rad_s(:);"
    "    b_dot_body = cross(field_body_t, angular_rate_rad_s);"
    "    dipole_raw = -k_gain * b_dot_body;"
    "    dipole_cmd_am2 = zeros(3, 1);"
    "    for idx = 1:3"
    "        dipole_cmd_am2(idx) = max(min(dipole_raw(idx), dipole_limit_am2), -dipole_limit_am2);"
    "    end"
    "    magnetic_torque_nm = cross(dipole_cmd_am2, field_body_t);"
    "end"
], newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Rigid_Body_Dynamics']);
blk_dyn = sf.find('Path', [model_name '/Rigid_Body_Dynamics'], '-isa', 'Stateflow.EMChart');
blk_dyn.Script = char(join([
    "function [quaternion_dot, angular_accel_rad_s2] = fcn(quaternion_unit, angular_rate_rad_s, torque_body_nm, inertia_body, inertia_body_inv)"
    "    quaternion_unit = quaternion_unit(:);"
    "    angular_rate_rad_s = angular_rate_rad_s(:);"
    "    torque_body_nm = torque_body_nm(:);"
    "    q0 = quaternion_unit(1); q1 = quaternion_unit(2); q2 = quaternion_unit(3); q3 = quaternion_unit(4);"
    "    wx = angular_rate_rad_s(1); wy = angular_rate_rad_s(2); wz = angular_rate_rad_s(3);"
    "    quaternion_dot = 0.5 * [-q1*wx - q2*wy - q3*wz; q0*wx - q3*wy + q2*wz; q3*wx + q0*wy - q1*wz; -q2*wx + q1*wy + q0*wz];"
    "    angular_momentum = inertia_body * angular_rate_rad_s;"
    "    angular_accel_rad_s2 = inertia_body_inv * (torque_body_nm - cross(angular_rate_rad_s, angular_momentum));"
    "end"
], newline));

add_block('simulink/Continuous/Integrator', [model_name '/Quaternion_Integrator']);
set_param([model_name '/Quaternion_Integrator'], 'InitialCondition', 'bdot_initial_quaternion');
add_block('simulink/Continuous/Integrator', [model_name '/Angular_Rate_Integrator']);
set_param([model_name '/Angular_Rate_Integrator'], 'InitialCondition', 'bdot_initial_rates_rad_s');
add_block('simulink/Sources/Clock', [model_name '/Simulation_Time_s']);

const_specs = {
    'Orbit_Radius_m', 'bdot_orbit_radius_m';
    'Mean_Motion_rad_s', 'bdot_mean_motion_rad_s';
    'Inclination_rad', 'bdot_inclination_rad';
    'RAAN_rad', 'bdot_raan_rad';
    'Arg_Lat_Init_rad', 'bdot_arg_lat_init_rad';
    'Dipole_Tilt_rad', 'bdot_dipole_tilt_rad';
    'Earth_Rot_Rate_rad_s', 'bdot_earth_rot_rate_rad_s';
    'Dipole_Moment_T_m3', 'bdot_dipole_moment_t_m3';
    'Use_Fixed_Field', 'bdot_use_fixed_field';
    'Fixed_Field_ECI_T', 'bdot_fixed_field_eci';
    'Bcross_Gain', 'bdot_gain';
    'Dipole_Limit_Am2', 'bdot_dipole_limit_am2';
    'Inertia_Body_kg_m2', 'bdot_inertia_body';
    'Inertia_Body_Inv', 'bdot_inertia_body_inv'
};
for idx = 1:size(const_specs, 1)
    add_block('simulink/Sources/Constant', [model_name '/' const_specs{idx, 1}]);
    set_param([model_name '/' const_specs{idx, 1}], 'Value', const_specs{idx, 2});
end

log_specs = {
    'Log_Quaternion', 'quaternion_log';
    'Log_Angular_Rate', 'angular_rate_log';
    'Log_Field_Body', 'field_body_log';
    'Log_Field_ECI', 'field_eci_log';
    'Log_Dipole_Cmd', 'dipole_cmd_log';
    'Log_Magnetic_Torque', 'magnetic_torque_log'
};
for idx = 1:size(log_specs, 1)
    add_block('simulink/Sinks/To Workspace', [model_name '/' log_specs{idx, 1}]);
    set_param([model_name '/' log_specs{idx, 1}], 'VariableName', log_specs{idx, 2}, 'SaveFormat', 'Array', 'SampleTime', '-1');
end

set_sf_sizes(blk_norm, {'quaternion_raw', 'quaternion_unit'}, {'[4 1]', '[4 1]'});
set_sf_sizes(blk_field, {'time_s', 'quaternion_unit', 'orbit_radius_m', 'mean_motion_rad_s', 'inclination_rad', 'raan_rad', 'arg_lat_init_rad', 'dipole_tilt_rad', 'earth_rot_rate_rad_s', 'dipole_moment_t_m3', 'use_fixed_field', 'fixed_field_eci', 'field_body_t', 'field_eci_t'}, ...
    {'[1 1]', '[4 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[1 1]', '[3 1]', '[3 1]', '[3 1]'});
set_sf_sizes(blk_ctrl, {'field_body_t', 'angular_rate_rad_s', 'k_gain', 'dipole_limit_am2', 'magnetic_torque_nm', 'dipole_cmd_am2'}, ...
    {'[3 1]', '[3 1]', '[1 1]', '[1 1]', '[3 1]', '[3 1]'});
set_sf_sizes(blk_dyn, {'quaternion_unit', 'angular_rate_rad_s', 'torque_body_nm', 'inertia_body', 'inertia_body_inv', 'quaternion_dot', 'angular_accel_rad_s2'}, ...
    {'[4 1]', '[3 1]', '[3 1]', '[3 3]', '[3 3]', '[4 1]', '[3 1]'});

add_line(model_name, 'Quaternion_Integrator/1', 'Quaternion_Normalizer/1');
add_line(model_name, 'Simulation_Time_s/1', 'Geomagnetic_Field_Model/1');
add_line(model_name, 'Quaternion_Normalizer/1', 'Geomagnetic_Field_Model/2');
add_line(model_name, 'Orbit_Radius_m/1', 'Geomagnetic_Field_Model/3');
add_line(model_name, 'Mean_Motion_rad_s/1', 'Geomagnetic_Field_Model/4');
add_line(model_name, 'Inclination_rad/1', 'Geomagnetic_Field_Model/5');
add_line(model_name, 'RAAN_rad/1', 'Geomagnetic_Field_Model/6');
add_line(model_name, 'Arg_Lat_Init_rad/1', 'Geomagnetic_Field_Model/7');
add_line(model_name, 'Dipole_Tilt_rad/1', 'Geomagnetic_Field_Model/8');
add_line(model_name, 'Earth_Rot_Rate_rad_s/1', 'Geomagnetic_Field_Model/9');
add_line(model_name, 'Dipole_Moment_T_m3/1', 'Geomagnetic_Field_Model/10');
add_line(model_name, 'Use_Fixed_Field/1', 'Geomagnetic_Field_Model/11');
add_line(model_name, 'Fixed_Field_ECI_T/1', 'Geomagnetic_Field_Model/12');

add_line(model_name, 'Geomagnetic_Field_Model/1', 'Bcross_Detumble_Controller/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Bcross_Detumble_Controller/2');
add_line(model_name, 'Bcross_Gain/1', 'Bcross_Detumble_Controller/3');
add_line(model_name, 'Dipole_Limit_Am2/1', 'Bcross_Detumble_Controller/4');

add_line(model_name, 'Quaternion_Normalizer/1', 'Rigid_Body_Dynamics/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Rigid_Body_Dynamics/2');
add_line(model_name, 'Bcross_Detumble_Controller/1', 'Rigid_Body_Dynamics/3');
add_line(model_name, 'Inertia_Body_kg_m2/1', 'Rigid_Body_Dynamics/4');
add_line(model_name, 'Inertia_Body_Inv/1', 'Rigid_Body_Dynamics/5');

add_line(model_name, 'Rigid_Body_Dynamics/1', 'Quaternion_Integrator/1');
add_line(model_name, 'Rigid_Body_Dynamics/2', 'Angular_Rate_Integrator/1');

add_line(model_name, 'Quaternion_Normalizer/1', 'Log_Quaternion/1');
add_line(model_name, 'Angular_Rate_Integrator/1', 'Log_Angular_Rate/1');
add_line(model_name, 'Geomagnetic_Field_Model/1', 'Log_Field_Body/1');
add_line(model_name, 'Geomagnetic_Field_Model/2', 'Log_Field_ECI/1');
add_line(model_name, 'Bcross_Detumble_Controller/2', 'Log_Dipole_Cmd/1');
add_line(model_name, 'Bcross_Detumble_Controller/1', 'Log_Magnetic_Torque/1');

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
