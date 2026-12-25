function cfg = init_realistic_adcs_workspace(cfg_override)
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));

cfg = cubesat_default_config();
if nargin >= 1 && isstruct(cfg_override)
    fns = fieldnames(cfg_override);
    for idx = 1:numel(fns)
        cfg.(fns{idx}) = cfg_override.(fns{idx});
    end
end

semi_major_m = cfg.radius_earth_mean + cfg.altitude_m;
inc_rad = deg2rad(cfg.inclination_deg);
raan_rad = deg2rad(cfg.raan_deg);
arg_p_rad = deg2rad(cfg.arg_perigee_deg);
true_anom_rad = deg2rad(cfg.arg_lat_deg);
[r0_eci, v0_eci] = kepler_to_eci(semi_major_m, cfg.eccentricity, inc_rad, raan_rad, arg_p_rad, true_anom_rad, cfg.mu_earth);
[g_mat, h_mat] = igrf13_coeffs_2025();

mean_motion = sqrt(cfg.mu_earth / (semi_major_m ^ 3));
t_orb = 2 * pi / mean_motion;
b_sq_vals = zeros(180, 1);
for k = 1:180
    tk = (k - 1) * t_orb / 180;
    uk = true_anom_rad + mean_motion * tk;
    [rk, ~] = kepler_to_eci(semi_major_m, cfg.eccentricity, inc_rad, raan_rad, arg_p_rad, uk, cfg.mu_earth);
    if cfg.enable_igrf > 0.5
        bk = igrf13_field_eci(rk, cfg.gmst0_rad + cfg.earth_rot_rate * tk, g_mat, h_mat);
    else
        bk = tilted_dipole_field_eci(tk, semi_major_m, mean_motion, inc_rad, raan_rad, true_anom_rad, deg2rad(11.5), cfg.earth_rot_rate, 3.12e-5 * (cfg.radius_earth_mean ^ 3));
    end
    b_sq_vals(k) = dot(bk, bk);
end
b_rms_sq = mean(b_sq_vals);
j_min = min(eig(cfg.inertia_body));
duty_factor = 1.0;
if cfg.enable_mtq_blanking > 0.5
    duty_factor = (cfg.mtq_cycle_period_s - cfg.mtq_blank_window_s) / cfg.mtq_cycle_period_s;
end
if ~isfield(cfg, 'detumble_gain')
    cfg.detumble_gain = avanzini_giulietti_gain(mean_motion, inc_rad, j_min, b_rms_sq) / duty_factor;
end

q0 = cfg.initial_quaternion(:) / norm(cfg.initial_quaternion);
rng(cfg.rng_seed);
if cfg.enable_sensor_errors > 0.5 && cfg.enable_mekf > 0.5
    att_err0 = cfg.mekf_init_att_std_rad * randn(3, 1);
    ang0 = norm(att_err0);
    if ang0 > 1e-10
        dq0 = [cos(0.5 * ang0); (att_err0 / ang0) * sin(0.5 * ang0)];
    else
        dq0 = [1; 0.5 * att_err0];
    end
    q_est0 = quaternion_multiply(q0, dq0);
    q_est0 = q_est0 / norm(q_est0);
    b_est0 = zeros(3, 1);
else
    q_est0 = q0;
    b_est0 = zeros(3, 1);
end
P0 = blkdiag((cfg.mekf_init_att_std_rad ^ 2) * eye(3), (cfg.mekf_init_bias_std_rad_s ^ 2) * eye(3));

assignin('base', 'adcs_sample_time_s', cfg.sample_time_s);
assignin('base', 'adcs_stop_time_s', cfg.stop_time_s);
assignin('base', 'adcs_r0_eci', r0_eci);
assignin('base', 'adcs_v0_eci', v0_eci);
assignin('base', 'adcs_q0', q0);
assignin('base', 'adcs_w0', cfg.initial_rates_rad_s(:));
assignin('base', 'adcs_om0', cfg.initial_wheel_speed_rad_s(:));
assignin('base', 'adcs_q_est0', q_est0);
assignin('base', 'adcs_b_est0', b_est0);
assignin('base', 'adcs_P0_vec', P0(:));
assignin('base', 'adcs_gyro_bias0', cfg.gyro_bias_init_rad_s(:) * cfg.enable_sensor_errors);
assignin('base', 'adcs_mu_earth', cfg.mu_earth);
assignin('base', 'adcs_radius_earth_eq', cfg.radius_earth_eq);
assignin('base', 'adcs_radius_earth_mean', cfg.radius_earth_mean);
assignin('base', 'adcs_j2_earth', cfg.j2_earth);
assignin('base', 'adcs_earth_rot_rate', cfg.earth_rot_rate);
assignin('base', 'adcs_gmst0_rad', cfg.gmst0_rad);
assignin('base', 'adcs_sun_lon0_rad', cfg.sun_ecliptic_lon_rad);
assignin('base', 'adcs_igrf_g', g_mat);
assignin('base', 'adcs_igrf_h', h_mat);
assignin('base', 'adcs_inertia_body', cfg.inertia_body);
assignin('base', 'adcs_inertia_body_inv', inv(cfg.inertia_body));
assignin('base', 'adcs_inertia_wheel', cfg.wheel_inertia);
assignin('base', 'adcs_inertia_wheel_inv', inv(cfg.wheel_inertia));
assignin('base', 'adcs_residual_dipole', cfg.residual_dipole_am2(:));
assignin('base', 'adcs_cp_minus_cg', cfg.cp_minus_cg_m(:));
assignin('base', 'adcs_side_length_m', cfg.side_length_m);
assignin('base', 'adcs_drag_coeff', cfg.drag_coeff);
assignin('base', 'adcs_reflectivity_coeff', cfg.reflectivity_coeff);
assignin('base', 'adcs_srp_pressure_pa', cfg.srp_pressure_pa);
assignin('base', 'adcs_dipole_limit', cfg.dipole_limit_am2);
assignin('base', 'adcs_mtq_cycle_s', cfg.mtq_cycle_period_s);
assignin('base', 'adcs_mtq_blank_s', cfg.mtq_blank_window_s);
assignin('base', 'adcs_wheel_torque_limit', cfg.wheel_torque_limit_nm);
assignin('base', 'adcs_wheel_rated_speed', cfg.wheel_rated_speed_rad_s);
assignin('base', 'adcs_wheel_max_speed', cfg.wheel_max_speed_rad_s);
assignin('base', 'adcs_wheel_viscous', cfg.wheel_viscous_friction);
assignin('base', 'adcs_wheel_coulomb', cfg.wheel_coulomb_friction);
assignin('base', 'adcs_mag_noise_std', cfg.mag_noise_std_t);
assignin('base', 'adcs_mag_bias', cfg.mag_bias_t(:));
assignin('base', 'adcs_gyro_arw', cfg.gyro_arw_rad_s_sqrthz);
assignin('base', 'adcs_gyro_rrw', cfg.gyro_rrw_rad_s32);
assignin('base', 'adcs_sun_noise_std', cfg.sun_noise_std_rad);
assignin('base', 'adcs_mekf_mag_dir_std', cfg.mekf_mag_dir_std_rad);
assignin('base', 'adcs_mekf_sun_dir_std', cfg.mekf_sun_dir_std_rad);
assignin('base', 'adcs_detumble_gain', cfg.detumble_gain);
assignin('base', 'adcs_kp_nadir', cfg.kp_nadir);
assignin('base', 'adcs_kd_nadir', cfg.kd_nadir);
assignin('base', 'adcs_desat_rate_gain', cfg.desat_rate_gain);
assignin('base', 'adcs_detumble_exit_rate', cfg.detumble_exit_rate_rad_s);
assignin('base', 'adcs_detumble_reenter_rate', cfg.detumble_reenter_rate_rad_s);
assignin('base', 'adcs_desat_enter_speed', cfg.desat_enter_frac * cfg.wheel_rated_speed_rad_s);
assignin('base', 'adcs_desat_exit_speed', cfg.desat_exit_frac * cfg.wheel_rated_speed_rad_s);
assignin('base', 'adcs_enable_j2', cfg.enable_j2);
assignin('base', 'adcs_enable_igrf', cfg.enable_igrf);
assignin('base', 'adcs_enable_disturbances', cfg.enable_disturbances);
assignin('base', 'adcs_enable_sensor_errors', cfg.enable_sensor_errors);
assignin('base', 'adcs_enable_mtq_blanking', cfg.enable_mtq_blanking);
assignin('base', 'adcs_enable_wheel_friction', cfg.enable_wheel_friction);
assignin('base', 'adcs_enable_mekf', cfg.enable_mekf);
assignin('base', 'adcs_forced_mode', cfg.forced_mode);
assignin('base', 'adcs_rng_seed', cfg.rng_seed);
assignin('base', 'adcs_mean_motion', mean_motion);
assignin('base', 'adcs_orbit_radius', semi_major_m);
assignin('base', 'adcs_inclination_rad', inc_rad);
assignin('base', 'adcs_raan_rad', raan_rad);
assignin('base', 'adcs_arg_lat_rad', true_anom_rad);
end
