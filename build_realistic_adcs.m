function [sim_out, cfg] = build_realistic_adcs(cfg_override, run_sim)
if nargin < 1
    cfg_override = struct();
end
if nargin < 2
    run_sim = true;
end

repo_root = fileparts(mfilename('fullpath'));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
models_dir = fullfile(repo_root, 'models');
if ~exist(models_dir, 'dir')
    mkdir(models_dir);
end

cfg = init_realistic_adcs_workspace(cfg_override);

model_name = 'CubeSat_ADCS_Realistic';
if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
new_system(model_name);
set_param(model_name, 'SolverType', 'Fixed-step');
set_param(model_name, 'Solver', 'ode4');
set_param(model_name, 'FixedStep', 'adcs_sample_time_s');
set_param(model_name, 'StopTime', 'adcs_stop_time_s');
set_param(model_name, 'ReturnWorkspaceOutputs', 'on');
set_param(model_name, 'InitFcn', 'if ~exist(''adcs_sample_time_s'',''var''), init_realistic_adcs_workspace(); end');

sf = sfroot;

add_block('simulink/Sources/Clock', [model_name '/Simulation_Time_s']);

sub_env = [model_name '/Orbit_And_Environment'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_env);
clear_subsystem(sub_env);
add_inports(sub_env, {'Time_s', 'Quaternion_True'});
add_outports(sub_env, {'Pos_ECI_m', 'Vel_ECI_m_s', 'Field_ECI_T', 'Field_Body_T', 'Sun_ECI_Unit', 'In_Eclipse', 'Q_Target_LVLH', 'W_Target_LVLH', 'Disturbance_Torque_Nm'});
add_block('simulink/Continuous/Integrator', [sub_env '/Orbit_Position_Integrator']);
set_param([sub_env '/Orbit_Position_Integrator'], 'InitialCondition', 'adcs_r0_eci');
add_block('simulink/Continuous/Integrator', [sub_env '/Orbit_Velocity_Integrator']);
set_param([sub_env '/Orbit_Velocity_Integrator'], 'InitialCondition', 'adcs_v0_eci');
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_env '/Orbit_And_Environment_Core']);
blk_env = sf.find('Path', [sub_env '/Orbit_And_Environment_Core'], '-isa', 'Stateflow.EMChart');
blk_env.Script = char(join([
    "function [accel_eci, field_eci_t, field_body_t, sun_eci, in_eclipse, q_lvlh, w_lvlh, tau_dist] = fcn(time_s, pos_eci, vel_eci, q_true, mu_earth, radius_eq, radius_mean, j2_earth, w_earth, gmst0, sun_lon0, g_mat, h_mat, J_body, m_res, cp_cg, side_m, cd, cr, p_srp, enable_j2, enable_igrf, enable_dist, orb_rad, n_orb, inc_rad, raan_rad, u0_rad)"
    "    pos_eci = pos_eci(:); vel_eci = vel_eci(:); q_true = q_true(:);"
    "    accel_eci = orbit_j2_accel_eci(pos_eci, mu_earth, radius_eq, j2_earth, enable_j2);"
    "    gmst = gmst0 + w_earth * time_s;"
    "    if enable_igrf > 0.5"
    "        field_eci_t = igrf13_field_eci(pos_eci, gmst, g_mat, h_mat);"
    "    else"
    "        field_eci_t = tilted_dipole_field_eci(time_s, orb_rad, n_orb, inc_rad, raan_rad, u0_rad, deg2rad(11.5), w_earth, 3.12e-5 * (radius_mean ^ 3));"
    "    end"
    "    dcm_b_from_i = quaternion_to_dcm_body_from_inertial(q_true);"
    "    field_body_t = dcm_b_from_i * field_eci_t;"
    "    [sun_eci, in_eclipse] = sun_ephemeris_and_eclipse(pos_eci, time_s, sun_lon0, radius_mean);"
    "    [q_lvlh, w_lvlh] = lvlh_target_frame(pos_eci, vel_eci);"
    "    if enable_dist > 0.5"
    "        [tau_dist, ~, ~, ~, ~] = disturbance_torques_body(pos_eci, vel_eci, dcm_b_from_i, field_body_t, sun_eci, in_eclipse, J_body, mu_earth, radius_mean, w_earth, m_res, cp_cg, side_m, cd, cr, p_srp);"
    "    else"
    "        tau_dist = zeros(3, 1);"
    "    end"
    "end"
], newline));
set_sf_sizes(blk_env, ...
    {'time_s','pos_eci','vel_eci','q_true','mu_earth','radius_eq','radius_mean','j2_earth','w_earth','gmst0','sun_lon0','g_mat','h_mat','J_body','m_res','cp_cg','side_m','cd','cr','p_srp','enable_j2','enable_igrf','enable_dist','orb_rad','n_orb','inc_rad','raan_rad','u0_rad','accel_eci','field_eci_t','field_body_t','sun_eci','in_eclipse','q_lvlh','w_lvlh','tau_dist'}, ...
    {'[1 1]','[3 1]','[3 1]','[4 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[13 14]','[13 14]','[3 3]','[3 1]','[3 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[3 1]','[3 1]','[3 1]','[3 1]','[1 1]','[4 1]','[3 1]','[3 1]'});
env_consts = {
    'Mu_Earth','adcs_mu_earth'; 'Radius_Eq','adcs_radius_earth_eq'; 'Radius_Mean','adcs_radius_earth_mean';
    'J2_Earth','adcs_j2_earth'; 'Earth_Rot','adcs_earth_rot_rate'; 'GMST0','adcs_gmst0_rad';
    'Sun_Lon0','adcs_sun_lon0_rad'; 'IGRF_G','adcs_igrf_g'; 'IGRF_H','adcs_igrf_h';
    'J_Body','adcs_inertia_body'; 'Res_Dipole','adcs_residual_dipole'; 'CP_CG','adcs_cp_minus_cg';
    'Side_m','adcs_side_length_m'; 'Cd','adcs_drag_coeff'; 'Cr','adcs_reflectivity_coeff';
    'P_SRP','adcs_srp_pressure_pa'; 'En_J2','adcs_enable_j2'; 'En_IGRF','adcs_enable_igrf';
    'En_Dist','adcs_enable_disturbances'; 'Orb_Rad','adcs_orbit_radius'; 'N_Orb','adcs_mean_motion';
    'Inc_Rad','adcs_inclination_rad'; 'RAAN_Rad','adcs_raan_rad'; 'U0_Rad','adcs_arg_lat_rad'
};
add_constants(sub_env, env_consts);
add_line(sub_env, 'Time_s/1', 'Orbit_And_Environment_Core/1');
add_line(sub_env, 'Orbit_Position_Integrator/1', 'Orbit_And_Environment_Core/2');
add_line(sub_env, 'Orbit_Velocity_Integrator/1', 'Orbit_And_Environment_Core/3');
add_line(sub_env, 'Quaternion_True/1', 'Orbit_And_Environment_Core/4');
for idx = 1:size(env_consts, 1)
    add_line(sub_env, [env_consts{idx, 1} '/1'], sprintf('Orbit_And_Environment_Core/%d', idx + 4));
end
add_line(sub_env, 'Orbit_Velocity_Integrator/1', 'Orbit_Position_Integrator/1');
add_line(sub_env, 'Orbit_And_Environment_Core/1', 'Orbit_Velocity_Integrator/1');
add_line(sub_env, 'Orbit_Position_Integrator/1', 'Pos_ECI_m/1');
add_line(sub_env, 'Orbit_Velocity_Integrator/1', 'Vel_ECI_m_s/1');
add_line(sub_env, 'Orbit_And_Environment_Core/2', 'Field_ECI_T/1');
add_line(sub_env, 'Orbit_And_Environment_Core/3', 'Field_Body_T/1');
add_line(sub_env, 'Orbit_And_Environment_Core/4', 'Sun_ECI_Unit/1');
add_line(sub_env, 'Orbit_And_Environment_Core/5', 'In_Eclipse/1');
add_line(sub_env, 'Orbit_And_Environment_Core/6', 'Q_Target_LVLH/1');
add_line(sub_env, 'Orbit_And_Environment_Core/7', 'W_Target_LVLH/1');
add_line(sub_env, 'Orbit_And_Environment_Core/8', 'Disturbance_Torque_Nm/1');
Simulink.BlockDiagram.arrangeSystem(sub_env);

sub_dyn = [model_name '/Spacecraft_Dynamics'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_dyn);
clear_subsystem(sub_dyn);
add_inports(sub_dyn, {'Wheel_Torque_Applied_Nm', 'Magnetic_Torque_Nm', 'Disturbance_Torque_Nm'});
add_outports(sub_dyn, {'Quaternion_True', 'Angular_Rate_True', 'Wheel_Speed_True'});
add_block('simulink/Continuous/Integrator', [sub_dyn '/Quaternion_Integrator']);
set_param([sub_dyn '/Quaternion_Integrator'], 'InitialCondition', 'adcs_q0');
add_block('simulink/Continuous/Integrator', [sub_dyn '/Angular_Rate_Integrator']);
set_param([sub_dyn '/Angular_Rate_Integrator'], 'InitialCondition', 'adcs_w0');
add_block('simulink/Continuous/Integrator', [sub_dyn '/Wheel_Speed_Integrator']);
set_param([sub_dyn '/Wheel_Speed_Integrator'], 'InitialCondition', 'adcs_om0');
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_dyn '/Quaternion_Normalizer']);
blk_qn = sf.find('Path', [sub_dyn '/Quaternion_Normalizer'], '-isa', 'Stateflow.EMChart');
blk_qn.Script = char(join([
    "function q_unit = fcn(q_raw)"
    "    q_raw = q_raw(:);"
    "    n = norm(q_raw);"
    "    if n < 1e-12"
    "        q_unit = [1; 0; 0; 0];"
    "    else"
    "        q_unit = q_raw / n;"
    "    end"
    "end"
], newline));
set_sf_sizes(blk_qn, {'q_raw','q_unit'}, {'[4 1]','[4 1]'});
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_dyn '/Rigid_Body_And_Wheel_EOM']);
blk_eom = sf.find('Path', [sub_dyn '/Rigid_Body_And_Wheel_EOM'], '-isa', 'Stateflow.EMChart');
blk_eom.Script = char(join([
    "function [q_dot, w_dot, om_dot] = fcn(q_unit, w_body, om_wheel, tau_w, tau_mag, tau_dist, J_b, J_b_inv, J_w, J_w_inv)"
    "    q_unit = q_unit(:); w_body = w_body(:); om_wheel = om_wheel(:);"
    "    tau_w = tau_w(:); tau_mag = tau_mag(:); tau_dist = tau_dist(:);"
    "    q_dot = quaternion_kinematics(q_unit, w_body);"
    "    H_total = J_b * w_body + J_w * om_wheel;"
    "    w_dot = J_b_inv * (-tau_w + tau_mag + tau_dist - cross(w_body, H_total));"
    "    om_dot = J_w_inv * tau_w;"
    "end"
], newline));
set_sf_sizes(blk_eom, ...
    {'q_unit','w_body','om_wheel','tau_w','tau_mag','tau_dist','J_b','J_b_inv','J_w','J_w_inv','q_dot','w_dot','om_dot'}, ...
    {'[4 1]','[3 1]','[3 1]','[3 1]','[3 1]','[3 1]','[3 3]','[3 3]','[3 3]','[3 3]','[4 1]','[3 1]','[3 1]'});
dyn_consts = {'J_Body','adcs_inertia_body'; 'J_Body_Inv','adcs_inertia_body_inv'; 'J_Wheel','adcs_inertia_wheel'; 'J_Wheel_Inv','adcs_inertia_wheel_inv'};
add_constants(sub_dyn, dyn_consts);
add_line(sub_dyn, 'Quaternion_Integrator/1', 'Quaternion_Normalizer/1');
add_line(sub_dyn, 'Quaternion_Normalizer/1', 'Rigid_Body_And_Wheel_EOM/1');
add_line(sub_dyn, 'Angular_Rate_Integrator/1', 'Rigid_Body_And_Wheel_EOM/2');
add_line(sub_dyn, 'Wheel_Speed_Integrator/1', 'Rigid_Body_And_Wheel_EOM/3');
add_line(sub_dyn, 'Wheel_Torque_Applied_Nm/1', 'Rigid_Body_And_Wheel_EOM/4');
add_line(sub_dyn, 'Magnetic_Torque_Nm/1', 'Rigid_Body_And_Wheel_EOM/5');
add_line(sub_dyn, 'Disturbance_Torque_Nm/1', 'Rigid_Body_And_Wheel_EOM/6');
add_line(sub_dyn, 'J_Body/1', 'Rigid_Body_And_Wheel_EOM/7');
add_line(sub_dyn, 'J_Body_Inv/1', 'Rigid_Body_And_Wheel_EOM/8');
add_line(sub_dyn, 'J_Wheel/1', 'Rigid_Body_And_Wheel_EOM/9');
add_line(sub_dyn, 'J_Wheel_Inv/1', 'Rigid_Body_And_Wheel_EOM/10');
add_line(sub_dyn, 'Rigid_Body_And_Wheel_EOM/1', 'Quaternion_Integrator/1');
add_line(sub_dyn, 'Rigid_Body_And_Wheel_EOM/2', 'Angular_Rate_Integrator/1');
add_line(sub_dyn, 'Rigid_Body_And_Wheel_EOM/3', 'Wheel_Speed_Integrator/1');
add_line(sub_dyn, 'Quaternion_Normalizer/1', 'Quaternion_True/1');
add_line(sub_dyn, 'Angular_Rate_Integrator/1', 'Angular_Rate_True/1');
add_line(sub_dyn, 'Wheel_Speed_Integrator/1', 'Wheel_Speed_True/1');
Simulink.BlockDiagram.arrangeSystem(sub_dyn);

sub_act = [model_name '/Actuators'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_act);
clear_subsystem(sub_act);
add_inports(sub_act, {'Time_s', 'Dipole_Cmd_Am2', 'Wheel_Torque_Cmd_Nm', 'Field_Body_T', 'Wheel_Speed_True'});
add_outports(sub_act, {'Magnetic_Torque_Nm', 'Dipole_Actual_Am2', 'Wheel_Torque_Applied_Nm', 'MTQ_Blank_Flag'});
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_act '/MTQ_And_Reaction_Wheel_Hardware']);
blk_act = sf.find('Path', [sub_act '/MTQ_And_Reaction_Wheel_Hardware'], '-isa', 'Stateflow.EMChart');
blk_act.Script = char(join([
    "function [tau_mag, m_act, tau_w_act, blank_flag] = fcn(time_s, m_cmd, tau_w_cmd, b_body, om_w, m_lim, cyc_s, blank_s, dt, en_blank, tw_lim, om_max, b_visc, tau_coul, en_fric)"
    "    m_cmd = m_cmd(:); tau_w_cmd = tau_w_cmd(:); b_body = b_body(:); om_w = om_w(:);"
    "    cyc_steps = max(1, round(cyc_s / dt));"
    "    blank_steps = max(1, round(blank_s / dt));"
    "    step_in_cyc = mod(floor(time_s / dt + 1e-6), cyc_steps);"
    "    if (en_blank > 0.5) && (step_in_cyc < blank_steps)"
    "        blank_flag = 1.0;"
    "        m_act = zeros(3, 1);"
    "    else"
    "        blank_flag = 0.0;"
    "        m_act = zeros(3, 1);"
    "        for i = 1:3"
    "            m_act(i) = max(min(m_cmd(i), m_lim), -m_lim);"
    "        end"
    "    end"
    "    tau_mag = cross(m_act, b_body);"
    "    tau_w_act = zeros(3, 1);"
    "    for i = 1:3"
    "        tw_sat = max(min(tau_w_cmd(i), tw_lim), -tw_lim);"
    "        if (om_w(i) >= om_max) && (tw_sat > 0)"
    "            tw_sat = 0.0;"
    "        elseif (om_w(i) <= -om_max) && (tw_sat < 0)"
    "            tw_sat = 0.0;"
    "        end"
    "        if en_fric > 0.5"
    "            tau_f = b_visc * om_w(i) + tau_coul * tanh(om_w(i) / 0.5);"
    "            tau_w_act(i) = tw_sat - tau_f;"
    "        else"
    "            tau_w_act(i) = tw_sat;"
    "        end"
    "    end"
    "end"
], newline));
set_sf_sizes(blk_act, ...
    {'time_s','m_cmd','tau_w_cmd','b_body','om_w','m_lim','cyc_s','blank_s','dt','en_blank','tw_lim','om_max','b_visc','tau_coul','en_fric','tau_mag','m_act','tau_w_act','blank_flag'}, ...
    {'[1 1]','[3 1]','[3 1]','[3 1]','[3 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[3 1]','[3 1]','[3 1]','[1 1]'});
act_consts = {
    'Dipole_Limit','adcs_dipole_limit'; 'MTQ_Cycle_s','adcs_mtq_cycle_s'; 'MTQ_Blank_s','adcs_mtq_blank_s';
    'Sample_Time_s','adcs_sample_time_s'; 'En_Blank','adcs_enable_mtq_blanking'; 'Wheel_Torque_Limit','adcs_wheel_torque_limit'; 'Wheel_Max_Speed','adcs_wheel_max_speed';
    'Wheel_Viscous','adcs_wheel_viscous'; 'Wheel_Coulomb','adcs_wheel_coulomb'; 'En_Fric','adcs_enable_wheel_friction'
};
add_constants(sub_act, act_consts);
add_line(sub_act, 'Time_s/1', 'MTQ_And_Reaction_Wheel_Hardware/1');
add_line(sub_act, 'Dipole_Cmd_Am2/1', 'MTQ_And_Reaction_Wheel_Hardware/2');
add_line(sub_act, 'Wheel_Torque_Cmd_Nm/1', 'MTQ_And_Reaction_Wheel_Hardware/3');
add_line(sub_act, 'Field_Body_T/1', 'MTQ_And_Reaction_Wheel_Hardware/4');
add_line(sub_act, 'Wheel_Speed_True/1', 'MTQ_And_Reaction_Wheel_Hardware/5');
for idx = 1:size(act_consts, 1)
    add_line(sub_act, [act_consts{idx, 1} '/1'], sprintf('MTQ_And_Reaction_Wheel_Hardware/%d', idx + 5));
end
add_line(sub_act, 'MTQ_And_Reaction_Wheel_Hardware/1', 'Magnetic_Torque_Nm/1');
add_line(sub_act, 'MTQ_And_Reaction_Wheel_Hardware/2', 'Dipole_Actual_Am2/1');
add_line(sub_act, 'MTQ_And_Reaction_Wheel_Hardware/3', 'Wheel_Torque_Applied_Nm/1');
add_line(sub_act, 'MTQ_And_Reaction_Wheel_Hardware/4', 'MTQ_Blank_Flag/1');
Simulink.BlockDiagram.arrangeSystem(sub_act);

sub_sen = [model_name '/Sensors'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_sen);
clear_subsystem(sub_sen);
add_inports(sub_sen, {'Time_s', 'Quaternion_True', 'Angular_Rate_True', 'Field_Body_T', 'Sun_ECI_Unit', 'In_Eclipse'});
add_outports(sub_sen, {'Mag_Meas_Body_T', 'Mag_Valid', 'Gyro_Meas_rad_s', 'Gyro_Bias_True_rad_s', 'Sun_Meas_Body', 'Sun_Valid'});
add_block('simulink/Discrete/Unit Delay', [sub_sen '/Gyro_Bias_Delay']);
set_param([sub_sen '/Gyro_Bias_Delay'], 'InitialCondition', 'adcs_gyro_bias0', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Discrete/Unit Delay', [sub_sen '/Mag_Hold_Delay']);
set_param([sub_sen '/Mag_Hold_Delay'], 'InitialCondition', '[0; 0; 0]', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Sources/Random Number', [sub_sen '/Noise_Mag_Unit']);
set_param([sub_sen '/Noise_Mag_Unit'], 'Mean', '[0; 0; 0]', 'Variance', '[1; 1; 1]', 'Seed', '[101; 102; 103] + adcs_rng_seed', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Sources/Random Number', [sub_sen '/Noise_Gyro_ARW_Unit']);
set_param([sub_sen '/Noise_Gyro_ARW_Unit'], 'Mean', '[0; 0; 0]', 'Variance', '[1; 1; 1]', 'Seed', '[201; 202; 203] + adcs_rng_seed', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Sources/Random Number', [sub_sen '/Noise_Gyro_RRW_Unit']);
set_param([sub_sen '/Noise_Gyro_RRW_Unit'], 'Mean', '[0; 0; 0]', 'Variance', '[1; 1; 1]', 'Seed', '[301; 302; 303] + adcs_rng_seed', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Sources/Random Number', [sub_sen '/Noise_Sun_Unit']);
set_param([sub_sen '/Noise_Sun_Unit'], 'Mean', '[0; 0; 0]', 'Variance', '[1; 1; 1]', 'Seed', '[401; 402; 403] + adcs_rng_seed', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_sen '/Sensor_Suite_Model']);
blk_sen = sf.find('Path', [sub_sen '/Sensor_Suite_Model'], '-isa', 'Stateflow.EMChart');
blk_sen.Script = char(join([
    "function [b_meas, mag_valid, w_meas, bias_next, s_meas, sun_valid] = fcn(time_s, q_true, w_true, b_body, s_eci, in_eclipse, bias_prev, b_prev, n_mag, n_arw, n_rrw, n_sun, dt, cyc_s, blank_s, en_blank, en_err, sig_b, b_bias, sig_arw, sig_rrw, sig_sun)"
    "    q_true = q_true(:); w_true = w_true(:); b_body = b_body(:); s_eci = s_eci(:);"
    "    bias_prev = bias_prev(:); b_prev = b_prev(:);"
    "    n_mag = n_mag(:); n_arw = n_arw(:); n_rrw = n_rrw(:); n_sun = n_sun(:);"
    "    cyc_steps = max(1, round(cyc_s / dt));"
    "    blank_steps = max(1, round(blank_s / dt));"
    "    step_in_cyc = mod(round(time_s / dt), cyc_steps);"
    "    if en_blank > 0.5"
    "        mag_sample_now = (step_in_cyc == blank_steps - 1);"
    "    else"
    "        mag_sample_now = true;"
    "    end"
    "    if mag_sample_now"
    "        mag_valid = 1.0;"
    "        if en_err > 0.5"
    "            b_meas = b_body + b_bias + sig_b * n_mag;"
    "        else"
    "            b_meas = b_body;"
    "        end"
    "    else"
    "        mag_valid = 0.0;"
    "        if norm(b_prev) < 1e-12"
    "            b_meas = b_body;"
    "        else"
    "            b_meas = b_prev;"
    "        end"
    "    end"
    "    if en_err > 0.5"
    "        w_meas = w_true + bias_prev + (sig_arw / sqrt(dt)) * n_arw;"
    "        bias_next = bias_prev + (sig_rrw * sqrt(dt)) * n_rrw;"
    "    else"
    "        w_meas = w_true;"
    "        bias_next = zeros(3, 1);"
    "    end"
    "    sun_sample_now = (step_in_cyc == blank_steps - 1);"
    "    if (in_eclipse < 0.5) && sun_sample_now"
    "        sun_valid = 1.0;"
    "        dcm_b_from_i = quaternion_to_dcm_body_from_inertial(q_true);"
    "        s_body = dcm_b_from_i * s_eci;"
    "        if en_err > 0.5"
    "            s_noisy = s_body + sig_sun * n_sun;"
    "            s_meas = s_noisy / norm(s_noisy);"
    "        else"
    "            s_meas = s_body;"
    "        end"
    "    else"
    "        sun_valid = 0.0;"
    "        s_meas = zeros(3, 1);"
    "    end"
    "end"
], newline));
set_sf_sizes(blk_sen, ...
    {'time_s','q_true','w_true','b_body','s_eci','in_eclipse','bias_prev','b_prev','n_mag','n_arw','n_rrw','n_sun','dt','cyc_s','blank_s','en_blank','en_err','sig_b','b_bias','sig_arw','sig_rrw','sig_sun','b_meas','mag_valid','w_meas','bias_next','s_meas','sun_valid'}, ...
    {'[1 1]','[4 1]','[3 1]','[3 1]','[3 1]','[1 1]','[3 1]','[3 1]','[3 1]','[3 1]','[3 1]','[3 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[3 1]','[1 1]','[1 1]','[1 1]','[3 1]','[1 1]','[3 1]','[3 1]','[3 1]','[1 1]'});
sen_consts = {
    'Sample_Time_s','adcs_sample_time_s'; 'MTQ_Cycle_s','adcs_mtq_cycle_s'; 'MTQ_Blank_s','adcs_mtq_blank_s'; 'En_Blank','adcs_enable_mtq_blanking';
    'En_Err','adcs_enable_sensor_errors'; 'Mag_Sigma_T','adcs_mag_noise_std'; 'Mag_Bias_T','adcs_mag_bias';
    'Gyro_ARW','adcs_gyro_arw'; 'Gyro_RRW','adcs_gyro_rrw'; 'Sun_Sigma_rad','adcs_sun_noise_std'
};
add_constants(sub_sen, sen_consts);
add_line(sub_sen, 'Time_s/1', 'Sensor_Suite_Model/1');
add_line(sub_sen, 'Quaternion_True/1', 'Sensor_Suite_Model/2');
add_line(sub_sen, 'Angular_Rate_True/1', 'Sensor_Suite_Model/3');
add_line(sub_sen, 'Field_Body_T/1', 'Sensor_Suite_Model/4');
add_line(sub_sen, 'Sun_ECI_Unit/1', 'Sensor_Suite_Model/5');
add_line(sub_sen, 'In_Eclipse/1', 'Sensor_Suite_Model/6');
add_line(sub_sen, 'Gyro_Bias_Delay/1', 'Sensor_Suite_Model/7');
add_line(sub_sen, 'Mag_Hold_Delay/1', 'Sensor_Suite_Model/8');
add_line(sub_sen, 'Noise_Mag_Unit/1', 'Sensor_Suite_Model/9');
add_line(sub_sen, 'Noise_Gyro_ARW_Unit/1', 'Sensor_Suite_Model/10');
add_line(sub_sen, 'Noise_Gyro_RRW_Unit/1', 'Sensor_Suite_Model/11');
add_line(sub_sen, 'Noise_Sun_Unit/1', 'Sensor_Suite_Model/12');
for idx = 1:size(sen_consts, 1)
    add_line(sub_sen, [sen_consts{idx, 1} '/1'], sprintf('Sensor_Suite_Model/%d', idx + 12));
end
add_line(sub_sen, 'Sensor_Suite_Model/1', 'Mag_Hold_Delay/1');
add_line(sub_sen, 'Sensor_Suite_Model/4', 'Gyro_Bias_Delay/1');
add_line(sub_sen, 'Sensor_Suite_Model/1', 'Mag_Meas_Body_T/1');
add_line(sub_sen, 'Sensor_Suite_Model/2', 'Mag_Valid/1');
add_line(sub_sen, 'Sensor_Suite_Model/3', 'Gyro_Meas_rad_s/1');
add_line(sub_sen, 'Gyro_Bias_Delay/1', 'Gyro_Bias_True_rad_s/1');
add_line(sub_sen, 'Sensor_Suite_Model/5', 'Sun_Meas_Body/1');
add_line(sub_sen, 'Sensor_Suite_Model/6', 'Sun_Valid/1');
Simulink.BlockDiagram.arrangeSystem(sub_sen);

sub_mekf = [model_name '/Attitude_MEKF'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_mekf);
clear_subsystem(sub_mekf);
add_inports(sub_mekf, {'Quaternion_True', 'Angular_Rate_True', 'Gyro_Meas_rad_s', 'Mag_Meas_Body_T', 'Mag_Valid', 'Field_ECI_T', 'Sun_Meas_Body', 'Sun_Valid', 'Sun_ECI_Unit'});
add_outports(sub_mekf, {'Quaternion_Est', 'Angular_Rate_Est', 'Bias_Est_rad_s', 'Cov_Diag_6'});
add_block('simulink/Discrete/Unit Delay', [sub_mekf '/Quat_Est_Delay']);
set_param([sub_mekf '/Quat_Est_Delay'], 'InitialCondition', 'adcs_q_est0', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Discrete/Unit Delay', [sub_mekf '/Bias_Est_Delay']);
set_param([sub_mekf '/Bias_Est_Delay'], 'InitialCondition', 'adcs_b_est0', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/Discrete/Unit Delay', [sub_mekf '/Cov_Vec_Delay']);
set_param([sub_mekf '/Cov_Vec_Delay'], 'InitialCondition', 'adcs_P0_vec', 'SampleTime', 'adcs_sample_time_s');
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_mekf '/MEKF_Estimator_Core']);
blk_mekf = sf.find('Path', [sub_mekf '/MEKF_Estimator_Core'], '-isa', 'Stateflow.EMChart');
blk_mekf.Script = char(join([
    "function [q_next, b_next, P_next_vec, w_est, P_diag] = fcn(q_true, w_true, w_gyro, b_meas, mag_valid, b_eci, s_meas, sun_valid, s_eci, q_prev, b_prev, P_prev_vec, dt, en_mekf, sig_arw, sig_rrw, sig_mag_dir, sig_sun_dir)"
    "    q_true = q_true(:); w_true = w_true(:); w_gyro = w_gyro(:);"
    "    b_meas = b_meas(:); b_eci = b_eci(:); s_meas = s_meas(:); s_eci = s_eci(:);"
    "    q_prev = q_prev(:); b_prev = b_prev(:); P_prev = reshape(P_prev_vec(:), 6, 6);"
    "    if en_mekf > 0.5"
    "        [q_next, b_next, P_next] = mekf_step(q_prev, b_prev, P_prev, w_gyro, dt, mag_valid, b_meas, b_eci, sun_valid, s_meas, s_eci, sig_arw, sig_rrw, sig_mag_dir, sig_sun_dir);"
    "        w_est = w_gyro - b_next;"
    "    else"
    "        q_next = q_true;"
    "        b_next = zeros(3, 1);"
    "        P_next = P_prev;"
    "        w_est = w_true;"
    "    end"
    "    P_next_vec = P_next(:);"
    "    P_diag = diag(P_next);"
    "end"
], newline));
set_sf_sizes(blk_mekf, ...
    {'q_true','w_true','w_gyro','b_meas','mag_valid','b_eci','s_meas','sun_valid','s_eci','q_prev','b_prev','P_prev_vec','dt','en_mekf','sig_arw','sig_rrw','sig_mag_dir','sig_sun_dir','q_next','b_next','P_next_vec','w_est','P_diag'}, ...
    {'[4 1]','[3 1]','[3 1]','[3 1]','[1 1]','[3 1]','[3 1]','[1 1]','[3 1]','[4 1]','[3 1]','[36 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[1 1]','[4 1]','[3 1]','[36 1]','[3 1]','[6 1]'});
mekf_consts = {
    'Sample_Time_s','adcs_sample_time_s'; 'En_MEKF','adcs_enable_mekf'; 'Gyro_ARW','adcs_gyro_arw';
    'Gyro_RRW','adcs_gyro_rrw'; 'Mag_Dir_Std','adcs_mekf_mag_dir_std'; 'Sun_Dir_Std','adcs_mekf_sun_dir_std'
};
add_constants(sub_mekf, mekf_consts);
add_line(sub_mekf, 'Quaternion_True/1', 'MEKF_Estimator_Core/1');
add_line(sub_mekf, 'Angular_Rate_True/1', 'MEKF_Estimator_Core/2');
add_line(sub_mekf, 'Gyro_Meas_rad_s/1', 'MEKF_Estimator_Core/3');
add_line(sub_mekf, 'Mag_Meas_Body_T/1', 'MEKF_Estimator_Core/4');
add_line(sub_mekf, 'Mag_Valid/1', 'MEKF_Estimator_Core/5');
add_line(sub_mekf, 'Field_ECI_T/1', 'MEKF_Estimator_Core/6');
add_line(sub_mekf, 'Sun_Meas_Body/1', 'MEKF_Estimator_Core/7');
add_line(sub_mekf, 'Sun_Valid/1', 'MEKF_Estimator_Core/8');
add_line(sub_mekf, 'Sun_ECI_Unit/1', 'MEKF_Estimator_Core/9');
add_line(sub_mekf, 'Quat_Est_Delay/1', 'MEKF_Estimator_Core/10');
add_line(sub_mekf, 'Bias_Est_Delay/1', 'MEKF_Estimator_Core/11');
add_line(sub_mekf, 'Cov_Vec_Delay/1', 'MEKF_Estimator_Core/12');
for idx = 1:size(mekf_consts, 1)
    add_line(sub_mekf, [mekf_consts{idx, 1} '/1'], sprintf('MEKF_Estimator_Core/%d', idx + 12));
end
add_line(sub_mekf, 'MEKF_Estimator_Core/1', 'Quat_Est_Delay/1');
add_line(sub_mekf, 'MEKF_Estimator_Core/2', 'Bias_Est_Delay/1');
add_line(sub_mekf, 'MEKF_Estimator_Core/3', 'Cov_Vec_Delay/1');
add_line(sub_mekf, 'MEKF_Estimator_Core/1', 'Quaternion_Est/1');
add_line(sub_mekf, 'MEKF_Estimator_Core/4', 'Angular_Rate_Est/1');
add_line(sub_mekf, 'MEKF_Estimator_Core/2', 'Bias_Est_rad_s/1');
add_line(sub_mekf, 'MEKF_Estimator_Core/5', 'Cov_Diag_6/1');
Simulink.BlockDiagram.arrangeSystem(sub_mekf);

sub_mm = [model_name '/Mode_Manager'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_mm);
clear_subsystem(sub_mm);
add_inports(sub_mm, {'Angular_Rate_Est', 'Wheel_Speed_True'});
add_outports(sub_mm, {'ADCS_Mode'});
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_mm '/Rate_And_Wheel_Norms']);
blk_rn = sf.find('Path', [sub_mm '/Rate_And_Wheel_Norms'], '-isa', 'Stateflow.EMChart');
blk_rn.Script = char(join([
    "function [rate_norm, wheel_max_abs] = fcn(w_est, om_wheel)"
    "    rate_norm = norm(w_est(:));"
    "    wheel_max_abs = max(abs(om_wheel(:)));"
    "end"
], newline));
set_sf_sizes(blk_rn, {'w_est','om_wheel','rate_norm','wheel_max_abs'}, {'[3 1]','[3 1]','[1 1]','[1 1]'});
add_block('sflib/Chart', [sub_mm '/ADCS_Mode_Stateflow']);
sf_chart = sf.find('Path', [sub_mm '/ADCS_Mode_Stateflow'], '-isa', 'Stateflow.Chart');
sf_chart.ChartUpdate = 'DISCRETE';
sf_chart.SampleTime = 'adcs_sample_time_s';
sf_chart.ActionLanguage = 'MATLAB';
add_sf_data(sf_chart, 'rate_norm', 'Input');
add_sf_data(sf_chart, 'wheel_max_abs', 'Input');
add_sf_data(sf_chart, 'w_exit', 'Input');
add_sf_data(sf_chart, 'w_reenter', 'Input');
add_sf_data(sf_chart, 'om_enter', 'Input');
add_sf_data(sf_chart, 'om_exit', 'Input');
add_sf_data(sf_chart, 'forced_mode', 'Input');
add_sf_data(sf_chart, 'mode_id', 'Output');

st_det = Stateflow.State(sf_chart);
st_det.Name = 'Detumble';
st_det.Position = [40 60 150 90];
st_det.LabelString = sprintf('Detumble\nentry: mode_id = 1;');

st_nad = Stateflow.State(sf_chart);
st_nad.Name = 'Nadir_Pointing';
st_nad.Position = [280 60 170 90];
st_nad.LabelString = sprintf('Nadir_Pointing\nentry: mode_id = 2;');

st_des = Stateflow.State(sf_chart);
st_des.Name = 'Desaturation';
st_des.Position = [540 60 160 90];
st_des.LabelString = sprintf('Desaturation\nentry: mode_id = 3;');

st_tf = Stateflow.State(sf_chart);
st_tf.Name = 'Torque_Free';
st_tf.Position = [280 220 170 80];
st_tf.LabelString = sprintf('Torque_Free\nentry: mode_id = 4;');

tr_def = Stateflow.Transition(sf_chart);
tr_def.Destination = st_det;
tr_def.DestinationOClock = 9;
tr_def.SourceEndPoint = [10 105];

tr_d_n = Stateflow.Transition(sf_chart);
tr_d_n.Source = st_det;
tr_d_n.Destination = st_nad;
tr_d_n.LabelString = '[(forced_mode == 2) || ((forced_mode == 0) && (rate_norm < w_exit))]';

tr_n_d = Stateflow.Transition(sf_chart);
tr_n_d.Source = st_nad;
tr_n_d.Destination = st_det;
tr_n_d.LabelString = '[(forced_mode == 1) || ((forced_mode == 0) && (rate_norm > w_reenter))]';

tr_n_ds = Stateflow.Transition(sf_chart);
tr_n_ds.Source = st_nad;
tr_n_ds.Destination = st_des;
tr_n_ds.LabelString = '[(forced_mode == 3) || ((forced_mode == 0) && (wheel_max_abs > om_enter))]';

tr_ds_n = Stateflow.Transition(sf_chart);
tr_ds_n.Source = st_des;
tr_ds_n.Destination = st_nad;
tr_ds_n.LabelString = '[(forced_mode == 2) || ((forced_mode == 0) && (wheel_max_abs < om_exit))]';

tr_ds_d = Stateflow.Transition(sf_chart);
tr_ds_d.Source = st_des;
tr_ds_d.Destination = st_det;
tr_ds_d.LabelString = '[(forced_mode == 1) || ((forced_mode == 0) && (rate_norm > w_reenter))]';

tr_d_tf = Stateflow.Transition(sf_chart);
tr_d_tf.Source = st_det;
tr_d_tf.Destination = st_tf;
tr_d_tf.LabelString = '[forced_mode == 4]';

tr_n_tf = Stateflow.Transition(sf_chart);
tr_n_tf.Source = st_nad;
tr_n_tf.Destination = st_tf;
tr_n_tf.LabelString = '[forced_mode == 4]';

mm_consts = {
    'Detumble_Exit_Rate','adcs_detumble_exit_rate'; 'Detumble_Reenter_Rate','adcs_detumble_reenter_rate';
    'Desat_Enter_Speed','adcs_desat_enter_speed'; 'Desat_Exit_Speed','adcs_desat_exit_speed';
    'Forced_Mode','adcs_forced_mode'
};
add_constants(sub_mm, mm_consts);
add_line(sub_mm, 'Angular_Rate_Est/1', 'Rate_And_Wheel_Norms/1');
add_line(sub_mm, 'Wheel_Speed_True/1', 'Rate_And_Wheel_Norms/2');
add_line(sub_mm, 'Rate_And_Wheel_Norms/1', 'ADCS_Mode_Stateflow/1');
add_line(sub_mm, 'Rate_And_Wheel_Norms/2', 'ADCS_Mode_Stateflow/2');
for idx = 1:size(mm_consts, 1)
    add_line(sub_mm, [mm_consts{idx, 1} '/1'], sprintf('ADCS_Mode_Stateflow/%d', idx + 2));
end
add_line(sub_mm, 'ADCS_Mode_Stateflow/1', 'ADCS_Mode/1');
Simulink.BlockDiagram.arrangeSystem(sub_mm);

sub_ctrl = [model_name '/Controllers'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_ctrl);
clear_subsystem(sub_ctrl);
add_inports(sub_ctrl, {'ADCS_Mode', 'Quaternion_Est', 'Angular_Rate_Est', 'Mag_Meas_Body_T', 'Wheel_Speed_True', 'Q_Target_LVLH', 'W_Target_LVLH'});
add_outports(sub_ctrl, {'Dipole_Cmd_Am2', 'Wheel_Torque_Cmd_Nm', 'Est_Pointing_Error_Deg'});
add_block('simulink/User-Defined Functions/MATLAB Function', [sub_ctrl '/ADCS_Control_Laws']);
blk_cl = sf.find('Path', [sub_ctrl '/ADCS_Control_Laws'], '-isa', 'Stateflow.EMChart');
blk_cl.Script = char(join([
    "function [m_cmd, tau_w_cmd, err_est_deg] = fcn(mode_id, q_est, w_est, b_meas, om_wheel, q_targ, w_targ_lvlh, k_detumble, kp_nadir, kd_nadir, k_desat, J_body, J_wheel)"
    "    q_est = q_est(:); w_est = w_est(:); b_meas = b_meas(:); om_wheel = om_wheel(:);"
    "    q_targ = q_targ(:); w_targ_lvlh = w_targ_lvlh(:);"
    "    qt_c = [q_targ(1); -q_targ(2); -q_targ(3); -q_targ(4)];"
    "    q_err = quaternion_multiply(qt_c, q_est);"
    "    if q_err(1) < 0"
    "        q_err = -q_err;"
    "    end"
    "    err_est_deg = 2 * acosd(min(1, max(-1, q_err(1))));"
    "    dcm_b_from_t = quaternion_to_dcm_body_from_inertial(q_err);"
    "    w_targ_body = dcm_b_from_t * w_targ_lvlh;"
    "    m_cmd = zeros(3, 1);"
    "    tau_w_cmd = zeros(3, 1);"
    "    if mode_id == 1"
    "        m_cmd = -k_detumble * cross(b_meas, w_est);"
    "        tau_w_cmd = zeros(3, 1);"
    "    elseif mode_id == 2"
    "        w_slew_max = deg2rad(2.5);"
    "        w_cmd = -(kp_nadir / kd_nadir) * q_err(2:4);"
    "        w_cmd_norm = norm(w_cmd);"
    "        if w_cmd_norm > w_slew_max"
    "            w_cmd = w_cmd * (w_slew_max / w_cmd_norm);"
    "        end"
    "        w_err = w_est - w_targ_body - w_cmd;"
    "        gyro_ff = cross(w_est, J_body * w_est + J_wheel * om_wheel);"
    "        tau_body_cmd = -kd_nadir * w_err + gyro_ff;"
    "        tau_w_cmd = -tau_body_cmd;"
    "        m_cmd = zeros(3, 1);"
    "    elseif mode_id == 3"
    "        w_slew_max = deg2rad(2.5);"
    "        w_cmd = -(kp_nadir / kd_nadir) * q_err(2:4);"
    "        w_cmd_norm = norm(w_cmd);"
    "        if w_cmd_norm > w_slew_max"
    "            w_cmd = w_cmd * (w_slew_max / w_cmd_norm);"
    "        end"
    "        w_err = w_est - w_targ_body - w_cmd;"
    "        gyro_ff = cross(w_est, J_body * w_est + J_wheel * om_wheel);"
    "        tau_body_cmd = -kd_nadir * w_err + gyro_ff;"
    "        tau_w_cmd = -tau_body_cmd;"
    "        b_sq = dot(b_meas, b_meas);"
    "        if b_sq > 1e-16"
    "            m_cmd = (k_desat / b_sq) * cross(J_wheel * om_wheel, b_meas);"
    "        end"
    "    else"
    "        m_cmd = zeros(3, 1);"
    "        tau_w_cmd = zeros(3, 1);"
    "    end"
    "end"
], newline));
set_sf_sizes(blk_cl, ...
    {'mode_id','q_est','w_est','b_meas','om_wheel','q_targ','w_targ_lvlh','k_detumble','kp_nadir','kd_nadir','k_desat','J_body','J_wheel','m_cmd','tau_w_cmd','err_est_deg'}, ...
    {'[1 1]','[4 1]','[3 1]','[3 1]','[3 1]','[4 1]','[3 1]','[1 1]','[1 1]','[1 1]','[1 1]','[3 3]','[3 3]','[3 1]','[3 1]','[1 1]'});
ctrl_consts = {
    'Detumble_Gain','adcs_detumble_gain'; 'Kp_Nadir','adcs_kp_nadir'; 'Kd_Nadir','adcs_kd_nadir';
    'Desat_Gain','adcs_desat_rate_gain'; 'J_Body','adcs_inertia_body'; 'J_Wheel','adcs_inertia_wheel'
};
add_constants(sub_ctrl, ctrl_consts);
add_line(sub_ctrl, 'ADCS_Mode/1', 'ADCS_Control_Laws/1');
add_line(sub_ctrl, 'Quaternion_Est/1', 'ADCS_Control_Laws/2');
add_line(sub_ctrl, 'Angular_Rate_Est/1', 'ADCS_Control_Laws/3');
add_line(sub_ctrl, 'Mag_Meas_Body_T/1', 'ADCS_Control_Laws/4');
add_line(sub_ctrl, 'Wheel_Speed_True/1', 'ADCS_Control_Laws/5');
add_line(sub_ctrl, 'Q_Target_LVLH/1', 'ADCS_Control_Laws/6');
add_line(sub_ctrl, 'W_Target_LVLH/1', 'ADCS_Control_Laws/7');
for idx = 1:size(ctrl_consts, 1)
    add_line(sub_ctrl, [ctrl_consts{idx, 1} '/1'], sprintf('ADCS_Control_Laws/%d', idx + 7));
end
add_line(sub_ctrl, 'ADCS_Control_Laws/1', 'Dipole_Cmd_Am2/1');
add_line(sub_ctrl, 'ADCS_Control_Laws/2', 'Wheel_Torque_Cmd_Nm/1');
add_line(sub_ctrl, 'ADCS_Control_Laws/3', 'Est_Pointing_Error_Deg/1');
Simulink.BlockDiagram.arrangeSystem(sub_ctrl);

add_line(model_name, 'Simulation_Time_s/1', 'Orbit_And_Environment/1');
add_line(model_name, 'Spacecraft_Dynamics/1', 'Orbit_And_Environment/2');

add_line(model_name, 'Simulation_Time_s/1', 'Sensors/1');
add_line(model_name, 'Spacecraft_Dynamics/1', 'Sensors/2');
add_line(model_name, 'Spacecraft_Dynamics/2', 'Sensors/3');
add_line(model_name, 'Orbit_And_Environment/4', 'Sensors/4');
add_line(model_name, 'Orbit_And_Environment/5', 'Sensors/5');
add_line(model_name, 'Orbit_And_Environment/6', 'Sensors/6');

add_line(model_name, 'Spacecraft_Dynamics/1', 'Attitude_MEKF/1');
add_line(model_name, 'Spacecraft_Dynamics/2', 'Attitude_MEKF/2');
add_line(model_name, 'Sensors/3', 'Attitude_MEKF/3');
add_line(model_name, 'Sensors/1', 'Attitude_MEKF/4');
add_line(model_name, 'Sensors/2', 'Attitude_MEKF/5');
add_line(model_name, 'Orbit_And_Environment/3', 'Attitude_MEKF/6');
add_line(model_name, 'Sensors/5', 'Attitude_MEKF/7');
add_line(model_name, 'Sensors/6', 'Attitude_MEKF/8');
add_line(model_name, 'Orbit_And_Environment/5', 'Attitude_MEKF/9');

add_line(model_name, 'Attitude_MEKF/2', 'Mode_Manager/1');
add_line(model_name, 'Spacecraft_Dynamics/3', 'Mode_Manager/2');

add_line(model_name, 'Mode_Manager/1', 'Controllers/1');
add_line(model_name, 'Attitude_MEKF/1', 'Controllers/2');
add_line(model_name, 'Attitude_MEKF/2', 'Controllers/3');
add_line(model_name, 'Sensors/1', 'Controllers/4');
add_line(model_name, 'Spacecraft_Dynamics/3', 'Controllers/5');
add_line(model_name, 'Orbit_And_Environment/7', 'Controllers/6');
add_line(model_name, 'Orbit_And_Environment/8', 'Controllers/7');

add_line(model_name, 'Simulation_Time_s/1', 'Actuators/1');
add_line(model_name, 'Controllers/1', 'Actuators/2');
add_line(model_name, 'Controllers/2', 'Actuators/3');
add_line(model_name, 'Orbit_And_Environment/4', 'Actuators/4');
add_line(model_name, 'Spacecraft_Dynamics/3', 'Actuators/5');

add_line(model_name, 'Actuators/3', 'Spacecraft_Dynamics/1');
add_line(model_name, 'Actuators/1', 'Spacecraft_Dynamics/2');
add_line(model_name, 'Orbit_And_Environment/9', 'Spacecraft_Dynamics/3');

log_map = {
    'Log_Pos_ECI', 'pos_eci_log', 'Orbit_And_Environment/1';
    'Log_Field_ECI', 'field_eci_log', 'Orbit_And_Environment/3';
    'Log_Sun_ECI', 'sun_eci_log', 'Orbit_And_Environment/5';
    'Log_Eclipse', 'eclipse_log', 'Orbit_And_Environment/6';
    'Log_Q_Target', 'q_target_log', 'Orbit_And_Environment/7';
    'Log_Q_True', 'q_true_log', 'Spacecraft_Dynamics/1';
    'Log_W_True', 'w_true_log', 'Spacecraft_Dynamics/2';
    'Log_Wheel_Speed', 'wheel_speed_log', 'Spacecraft_Dynamics/3';
    'Log_Q_Est', 'q_est_log', 'Attitude_MEKF/1';
    'Log_W_Est', 'w_est_log', 'Attitude_MEKF/2';
    'Log_Bias_Est', 'bias_est_log', 'Attitude_MEKF/3';
    'Log_Cov_Diag', 'cov_diag_log', 'Attitude_MEKF/4';
    'Log_Bias_True', 'bias_true_log', 'Sensors/4';
    'Log_Mag_Valid', 'mag_valid_log', 'Sensors/2';
    'Log_Mode', 'mode_log', 'Mode_Manager/1';
    'Log_Dipole_Act', 'dipole_actual_log', 'Actuators/2';
    'Log_Mag_Torque', 'mag_torque_log', 'Actuators/1';
    'Log_Est_Point_Err', 'est_pointing_err_deg_log', 'Controllers/3'
};
for idx = 1:size(log_map, 1)
    add_block('simulink/Sinks/To Workspace', [model_name '/' log_map{idx, 1}]);
    set_param([model_name '/' log_map{idx, 1}], 'VariableName', log_map{idx, 2}, 'SaveFormat', 'Array', 'SampleTime', 'adcs_sample_time_s');
    add_line(model_name, log_map{idx, 3}, [log_map{idx, 1} '/1']);
end

Simulink.BlockDiagram.arrangeSystem(model_name);
save_system(model_name, fullfile(models_dir, [model_name '.slx']));

if run_sim
    sim_out = sim(model_name);
else
    sim_out = [];
end
close_system(model_name, 0);
end

function clear_subsystem(sub_path)
blks = find_system(sub_path, 'SearchDepth', 1, 'LookUnderMasks', 'all');
for idx = 2:numel(blks)
    delete_block(blks{idx});
end
lines = find_system(sub_path, 'FindAll', 'on', 'SearchDepth', 1, 'type', 'line');
for idx = 1:numel(lines)
    delete_line(lines(idx));
end
end

function add_inports(sub_path, names)
for idx = 1:numel(names)
    add_block('simulink/Sources/In1', [sub_path '/' names{idx}]);
end
end

function add_outports(sub_path, names)
for idx = 1:numel(names)
    add_block('simulink/Sinks/Out1', [sub_path '/' names{idx}]);
end
end

function add_constants(sub_path, spec_cells)
for idx = 1:size(spec_cells, 1)
    add_block('simulink/Sources/Constant', [sub_path '/' spec_cells{idx, 1}]);
    set_param([sub_path '/' spec_cells{idx, 1}], 'Value', spec_cells{idx, 2});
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

function add_sf_data(chart_obj, data_name, scope_str)
d = Stateflow.Data(chart_obj);
d.Name = data_name;
d.Scope = scope_str;
end
