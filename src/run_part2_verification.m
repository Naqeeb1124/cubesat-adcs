function results = run_part2_verification(num_mc_runs)
if nargin < 1
    num_mc_runs = 200;
end
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
data_dir = fullfile(repo_root, 'data');
if ~exist(data_dir, 'dir')
    mkdir(data_dir);
end

results = struct();

cfg_p1_match = struct();
cfg_p1_match.inertia_body = diag([0.002, 0.002, 0.002]);
cfg_p1_match.eccentricity = 0.0;
cfg_p1_match.raan_deg = 0.0;
cfg_p1_match.arg_lat_deg = 0.0;
cfg_p1_match.inclination_deg = 51.6;
cfg_p1_match.initial_quaternion = [1; 0; 0; 0];
cfg_p1_match.initial_rates_rad_s = [0.5; -0.5; 0.2];
cfg_p1_match.enable_j2 = 0;
cfg_p1_match.enable_igrf = 0;
cfg_p1_match.enable_disturbances = 0;
cfg_p1_match.enable_sensor_errors = 0;
cfg_p1_match.enable_mtq_blanking = 0;
cfg_p1_match.enable_wheel_friction = 0;
cfg_p1_match.enable_mekf = 0;
cfg_p1_match.forced_mode = 1;
cfg_p1_match.stop_time_s = 5400;
cfg_p1_match.sample_time_s = 0.2;
out_p2_ideal = simulate_realistic_adcs(cfg_p1_match, true);

cfg_p1_ref = struct();
cfg_p1_ref.use_fixed_field = 0;
cfg_p1_ref.inclination_deg = 51.6;
cfg_p1_ref.raan_deg = 0.0;
cfg_p1_ref.arg_lat_init_deg = 0.0;
cfg_p1_ref.stop_time_s = 5400;
cfg_p1_ref.sample_time_s = 0.2;
sim_p1_ref = build_bdot_detumble(cfg_p1_ref);
w_p1_ref = squeeze(sim_p1_ref.get('angular_rate_log'));
if size(w_p1_ref, 1) == 3 && size(w_p1_ref, 2) ~= 3
    w_p1_ref = w_p1_ref';
end
p1_end_deg_s = rad2deg(norm(w_p1_ref(end, :)));
p2_end_deg_s = out_p2_ideal.final_rate_deg_s;
results.gate2a_p1_end_deg_s = p1_end_deg_s;
results.gate2a_p2_end_deg_s = p2_end_deg_s;
results.gate2a_diff_deg_s = abs(p1_end_deg_s - p2_end_deg_s);
results.gate2a_pass = results.gate2a_diff_deg_s < 0.01;

cfg_tf = struct();
cfg_tf.enable_disturbances = 0;
cfg_tf.enable_sensor_errors = 0;
cfg_tf.enable_mtq_blanking = 0;
cfg_tf.enable_wheel_friction = 0;
cfg_tf.enable_mekf = 0;
cfg_tf.forced_mode = 4;
cfg_tf.initial_rates_rad_s = [0.6; -0.4; 0.3];
cfg_tf.initial_wheel_speed_rad_s = [0; 0; 0];
cfg_tf.stop_time_s = 5600;
cfg_tf.sample_time_s = 0.05;
out_tf = simulate_realistic_adcs(cfg_tf, true);
J_b = cubesat_default_config().inertia_body;
n_tf = size(out_tf.w_true, 1);
ke_vec = zeros(n_tf, 1);
H_i_mat = zeros(n_tf, 3);
for idx = 1:n_tf
    wi = out_tf.w_true(idx, :)';
    qi = out_tf.q_true(idx, :)';
    ke_vec(idx) = 0.5 * (wi' * J_b * wi);
    H_i_mat(idx, :) = (quaternion_to_dcm_body_from_inertial(qi)' * (J_b * wi))';
end
results.gate2b_ke_rel_drift = max(abs(ke_vec - ke_vec(1))) / ke_vec(1);
results.gate2b_H_rel_drift = max(vecnorm(H_i_mat - H_i_mat(1, :), 2, 2)) / norm(H_i_mat(1, :));
results.gate2b_pass = (results.gate2b_ke_rel_drift < 1e-8) && (results.gate2b_H_rel_drift < 1e-8);

cfg_nom = struct();
cfg_nom.stop_time_s = 10800;
cfg_nom.sample_time_s = 0.1;
out_nom = simulate_realistic_adcs(cfg_nom, true);
results.gate2c_within3_frac = out_nom.mekf_within3_frac;
results.gate2c_mean_nees = out_nom.mekf_mean_nees;
results.gate2c_max_m_during_mag = out_nom.max_m_during_mag;
results.gate2c_est_point_mean_deg = out_nom.est_pointing_mean_deg;
results.gate2c_est_point_p95_deg = out_nom.est_pointing_p95_deg;
results.gate2c_true_point_mean_deg = out_nom.true_pointing_mean_deg;
results.gate2c_pass = (out_nom.mekf_within3_frac >= 0.95) && (out_nom.mekf_mean_nees >= 1.5) && (out_nom.mekf_mean_nees <= 12.0) && (out_nom.max_m_during_mag == 0);

cfg_build = struct('stop_time_s', 1200, 'sample_time_s', 0.1);
build_realistic_adcs(cfg_build, false);
evalin('base', 'clear adcs_*');
load_system(fullfile(repo_root, 'models', 'CubeSat_ADCS_Realistic.slx'));
assignin('base', 'adcs_override_stop', 1200);
set_param('CubeSat_ADCS_Realistic', 'StopTime', '600');
sim_manual = sim('CubeSat_ADCS_Realistic');
w_slx = squeeze(sim_manual.get('w_true_log'));
if size(w_slx, 1) == 3 && size(w_slx, 2) ~= 3
    w_slx = w_slx';
end
mv_slx = squeeze(sim_manual.get('mag_valid_log'));
m_slx = squeeze(sim_manual.get('dipole_actual_log'));
if size(m_slx, 1) == 3 && size(m_slx, 2) ~= 3
    m_slx = m_slx';
end
close_system('CubeSat_ADCS_Realistic', 0);
results.gate2d_slx_end_rate_deg_s = rad2deg(norm(w_slx(end, :)));
results.gate2d_slx_max_m_on_mag = max(vecnorm(m_slx(mv_slx > 0.5, :), 2, 2));
results.gate2d_pass = isfinite(results.gate2d_slx_end_rate_deg_s) && (results.gate2d_slx_max_m_on_mag == 0);

cfg_desat_demo = struct();
cfg_desat_demo.stop_time_s = 15000;
cfg_desat_demo.sample_time_s = 0.1;
cfg_desat_demo.initial_rates_rad_s = [0.22; -0.18; 0.12];
cfg_desat_demo.initial_wheel_speed_rad_s = [0; 0; 0];
cfg_desat_demo.residual_dipole_am2 = [0.018; -0.014; 0.011];
cfg_desat_demo.desat_rate_gain = 1.5e-2;
out_desat_demo = simulate_realistic_adcs(cfg_desat_demo, true);
results.desat_demo_triggered = out_desat_demo.desat_triggered;
results.desat_demo_end_rpm = max(abs(out_desat_demo.om_wheel(end, :))) * 60 / (2 * pi);

rng(202602, 'twister');
mc_cfgs = cell(num_mc_runs, 1);
base_cfg = cubesat_default_config();
for k = 1:num_mc_runs
    c = struct();
    c.stop_time_s = 12600;
    c.sample_time_s = 0.2;
    c.rng_seed = 1000 + k;
    c.inclination_deg = 45.0 + 53.0 * rand();
    c.raan_deg = 360.0 * rand();
    c.arg_lat_deg = 360.0 * rand();
    c.sun_ecliptic_lon_rad = 2 * pi * rand();
    q_rand = randn(4, 1);
    c.initial_quaternion = q_rand / norm(q_rand);
    w_mag = deg2rad(15.0 + 45.0 * rand());
    w_dir = randn(3, 1);
    w_dir = w_dir / norm(w_dir);
    c.initial_rates_rad_s = w_mag * w_dir;
    c.initial_wheel_speed_rad_s = (rand(3, 1) * 2 - 1) * 100.0;
    j_scale = 0.90 + 0.20 * rand(3, 1);
    c.inertia_body = base_cfg.inertia_body;
    c.inertia_body(1, 1) = base_cfg.inertia_body(1, 1) * j_scale(1);
    c.inertia_body(2, 2) = base_cfg.inertia_body(2, 2) * j_scale(2);
    c.inertia_body(3, 3) = base_cfg.inertia_body(3, 3) * j_scale(3);
    m_res_dir = randn(3, 1);
    m_res_dir = m_res_dir / norm(m_res_dir);
    c.residual_dipole_am2 = (0.5e-3 + 1.5e-3 * rand()) * m_res_dir;
    c.gyro_bias_init_rad_s = deg2rad(0.08) * randn(3, 1);
    c.mag_bias_t = 30e-9 * randn(3, 1);
    mc_cfgs{k} = c;
end

mc_detumble_min = zeros(num_mc_runs, 1);
mc_est_pt_mean = zeros(num_mc_runs, 1);
mc_est_pt_p95 = zeros(num_mc_runs, 1);
mc_true_pt_mean = zeros(num_mc_runs, 1);
mc_wheel_margin_rated = zeros(num_mc_runs, 1);
mc_wheel_margin_max = zeros(num_mc_runs, 1);
mc_max_wheel_rpm = zeros(num_mc_runs, 1);
mc_within3 = zeros(num_mc_runs, 1);
mc_nees = zeros(num_mc_runs, 1);
mc_failed = false(num_mc_runs, 1);
mc_init_rate_deg = zeros(num_mc_runs, 1);
mc_inc_deg = zeros(num_mc_runs, 1);

pool = gcp('nocreate');
if isempty(pool)
    parpool('local', 4);
end

parfor k = 1:num_mc_runs
    o = simulate_realistic_adcs(mc_cfgs{k}, false);
    mc_detumble_min(k) = o.detumble_time_min;
    mc_est_pt_mean(k) = o.est_pointing_mean_deg;
    mc_est_pt_p95(k) = o.est_pointing_p95_deg;
    mc_true_pt_mean(k) = o.true_pointing_mean_deg;
    mc_wheel_margin_rated(k) = o.wheel_speed_margin_rated;
    mc_wheel_margin_max(k) = o.wheel_speed_margin_max;
    mc_max_wheel_rpm(k) = o.max_wheel_rpm;
    mc_within3(k) = o.mekf_within3_frac;
    mc_nees(k) = o.mekf_mean_nees;
    mc_failed(k) = o.failed;
    mc_init_rate_deg(k) = rad2deg(norm(mc_cfgs{k}.initial_rates_rad_s));
    mc_inc_deg(k) = mc_cfgs{k}.inclination_deg;
end

mc = struct();
mc.num_runs = num_mc_runs;
mc.detumble_min = mc_detumble_min;
mc.est_pointing_mean_deg = mc_est_pt_mean;
mc.est_pointing_p95_deg = mc_est_pt_p95;
mc.true_pointing_mean_deg = mc_true_pt_mean;
mc.wheel_margin_rated = mc_wheel_margin_rated;
mc.wheel_margin_max = mc_wheel_margin_max;
mc.max_wheel_rpm = mc_max_wheel_rpm;
mc.mekf_within3 = mc_within3;
mc.mekf_nees = mc_nees;
mc.failed = mc_failed;
mc.failed_indices = find(mc_failed);
mc.init_rate_deg = mc_init_rate_deg;
mc.inc_deg = mc_inc_deg;
results.mc = mc;

valid_dt = mc_detumble_min(~isnan(mc_detumble_min));
valid_pt = mc_est_pt_mean(~isnan(mc_est_pt_mean));
results.gate2e_num_failed = sum(mc_failed);
results.gate2e_detumble_median_min = median(valid_dt);
results.gate2e_detumble_p95_min = prctile(valid_dt, 95);
results.gate2e_est_point_median_deg = median(valid_pt);
results.gate2e_est_point_p95_deg = prctile(valid_pt, 95);
results.gate2e_min_wheel_margin_max = min(mc_wheel_margin_max);
results.gate2e_pass = (num_mc_runs >= 200) && (sum(mc_failed) <= 5);

save(fullfile(data_dir, 'part2_results.mat'), 'results', 'out_nom', 'out_desat_demo', 'out_tf');

fprintf('=== PART 2 VERIFICATION GATES ===\n');
fprintf('Gate 2A (Part 1 equivalence): P1=%.4f vs P2=%.4f deg/s (diff=%.4e) -> PASS=%d\n', ...
    results.gate2a_p1_end_deg_s, results.gate2a_p2_end_deg_s, results.gate2a_diff_deg_s, results.gate2a_pass);
fprintf('Gate 2B (Conservation): KE drift=%.3e, |H_I| drift=%.3e -> PASS=%d\n', ...
    results.gate2b_ke_rel_drift, results.gate2b_H_rel_drift, results.gate2b_pass);
fprintf('Gate 2C (MEKF consistency): within 3-sigma=%.1f%%, mean NEES=%.2f, max|m|@mag=%.2e, est_pt=%.3f deg (true=%.3f deg) -> PASS=%d\n', ...
    100*results.gate2c_within3_frac, results.gate2c_mean_nees, results.gate2c_max_m_during_mag, ...
    results.gate2c_est_point_mean_deg, results.gate2c_true_point_mean_deg, results.gate2c_pass);
fprintf('Gate 2D (Manual Simulink open & run): end_rate=%.3f deg/s, max|m|@mag=%.2e -> PASS=%d\n', ...
    results.gate2d_slx_end_rate_deg_s, results.gate2d_slx_max_m_on_mag, results.gate2d_pass);
fprintf('Gate 2E (%d-run Monte Carlo): failed=%d, detumble med=%.1f min (p95=%.1f min), est_pt med=%.3f deg (p95=%.3f deg), min_wheel_margin=%.1f%% -> PASS=%d\n', ...
    num_mc_runs, results.gate2e_num_failed, results.gate2e_detumble_median_min, results.gate2e_detumble_p95_min, ...
    results.gate2e_est_point_median_deg, results.gate2e_est_point_p95_deg, 100*results.gate2e_min_wheel_margin_max, results.gate2e_pass);
fprintf('Desaturation demo: triggered=%d, end max wheel=%.1f RPM\n', results.desat_demo_triggered, results.desat_demo_end_rpm);
if ~isempty(mc.failed_indices)
    fprintf('Failed MC run indices: %s\n', mat2str(mc.failed_indices'));
    for fidx = mc.failed_indices'
        fprintf('  Run %d: inc=%.1f deg, w0=%.1f deg/s, t_det=%.1f min, est_pt_p95=%.2f deg, wheel_margin=%.1f%%\n', ...
            fidx, mc_inc_deg(fidx), mc_init_rate_deg(fidx), mc_detumble_min(fidx), mc_est_pt_p95(fidx), 100*mc_wheel_margin_max(fidx));
    end
end
end
