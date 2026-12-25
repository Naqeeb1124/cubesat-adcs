function cfg = cubesat_default_config()
cfg = struct();

cfg.mu_earth = 3.986004418e14;
cfg.radius_earth_eq = 6378.137e3;
cfg.radius_earth_mean = 6371.0e3;
cfg.j2_earth = 1.08262668e-3;
cfg.earth_rot_rate = 7.2921159e-5;
cfg.gmst0_rad = 0.0;

cfg.altitude_m = 500e3;
cfg.inclination_deg = 51.6;
cfg.raan_deg = 25.0;
cfg.arg_lat_deg = 15.0;
cfg.eccentricity = 0.001;
cfg.arg_perigee_deg = 0.0;
cfg.epoch_year = 2025.0;
cfg.sun_ecliptic_lon_rad = deg2rad(45.0);

cfg.inertia_body = [
     0.00210, -0.00008,  0.00005;
    -0.00008,  0.00190, -0.00004;
     0.00005, -0.00004,  0.00240
];
cfg.mass_kg = 1.33;
cfg.side_length_m = 0.10;
cfg.cp_minus_cg_m = [0.005; -0.004; 0.003];
cfg.drag_coeff = 2.2;
cfg.reflectivity_coeff = 1.3;
cfg.srp_pressure_pa = 4.56e-6;
cfg.residual_dipole_am2 = [0.0010; -0.0008; 0.0006];

cfg.dipole_limit_am2 = 0.20;
cfg.mtq_cycle_period_s = 1.0;
cfg.mtq_blank_window_s = 0.2;

cfg.wheel_inertia = diag([2.113e-6, 2.113e-6, 2.113e-6]);
cfg.wheel_torque_limit_nm = 2.3e-4;
cfg.wheel_rated_speed_rad_s = 8000 * 2 * pi / 60;
cfg.wheel_max_speed_rad_s = 10000 * 2 * pi / 60;
cfg.wheel_viscous_friction = 1.0e-8;
cfg.wheel_coulomb_friction = 3.0e-7;

cfg.mag_noise_std_t = 100e-9;
cfg.mag_bias_t = [25e-9; -20e-9; 15e-9];
cfg.mag_sample_period_s = 1.0;

cfg.gyro_arw_rad_s_sqrthz = deg2rad(0.014);
cfg.gyro_rrw_rad_s32 = 5.0e-6;
cfg.gyro_bias_init_rad_s = deg2rad([0.04; -0.05; 0.03]);

cfg.sun_noise_std_rad = deg2rad(0.17);
cfg.sun_sample_period_s = 1.0;

cfg.mekf_init_att_std_rad = deg2rad(6.0);
cfg.mekf_init_bias_std_rad_s = deg2rad(0.10);
cfg.mekf_mag_dir_std_rad = deg2rad(0.45);
cfg.mekf_sun_dir_std_rad = deg2rad(0.22);

cfg.kp_nadir = 1.5e-3;
cfg.kd_nadir = 6.0e-3;
cfg.desat_rate_gain = 3.0e-3;
cfg.detumble_exit_rate_rad_s = deg2rad(1.0);
cfg.detumble_reenter_rate_rad_s = deg2rad(5.0);
cfg.desat_enter_frac = 0.60;
cfg.desat_exit_frac = 0.25;

cfg.enable_j2 = 1;
cfg.enable_igrf = 1;
cfg.enable_disturbances = 1;
cfg.enable_sensor_errors = 1;
cfg.enable_mtq_blanking = 1;
cfg.enable_wheel_friction = 1;
cfg.enable_mekf = 1;
cfg.forced_mode = 0;

cfg.sample_time_s = 0.1;
cfg.stop_time_s = 10800;
cfg.initial_quaternion = [0.85; 0.30; -0.35; 0.25];
cfg.initial_quaternion = cfg.initial_quaternion / norm(cfg.initial_quaternion);
cfg.initial_rates_rad_s = [0.40; -0.35; 0.20];
cfg.initial_wheel_speed_rad_s = [0; 0; 0];
cfg.rng_seed = 42;
end
