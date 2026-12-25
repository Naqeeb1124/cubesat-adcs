function results = run_part1_verification()
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
data_dir = fullfile(repo_root, 'data');
if ~exist(data_dir, 'dir')
    mkdir(data_dir);
end

results = struct();

cfg_fixed = struct();
cfg_fixed.use_fixed_field = 1;
cfg_fixed.fixed_field_eci = [2e-5; 0; 4e-5];
cfg_fixed.bcross_gain = 4e5;
cfg_fixed.stop_time_s = 1000;
cfg_fixed.sample_time_s = 0.1;
sim_fixed = build_bdot_detumble(cfg_fixed);
w_fixed = squeeze(sim_fixed.get('angular_rate_log'));
if size(w_fixed, 1) == 3 && size(w_fixed, 2) ~= 3
    w_fixed = w_fixed';
end
w0_norm = norm(w_fixed(1, :));
w_end_fixed = norm(w_fixed(end, :));
b_hat = [2e-5; 0; 4e-5] / norm([2e-5; 0; 4e-5]);
w_expected_fixed = abs(dot([0.5; -0.5; 0.2], b_hat));
results.fixed_w0_rad_s = w0_norm;
results.fixed_wend_rad_s = w_end_fixed;
results.fixed_expected_rad_s = w_expected_fixed;
results.fixed_gate_pass = abs(w_end_fixed - w_expected_fixed) < 1e-4;
results.t_fixed_s = sim_fixed.tout;
results.w_fixed_norm_rad_s = vecnorm(w_fixed, 2, 2);

cfg_stall = struct();
cfg_stall.use_fixed_field = 0;
cfg_stall.inclination_deg = 51.6;
cfg_stall.bcross_gain = 4e5;
cfg_stall.stop_time_s = 5400;
cfg_stall.sample_time_s = 0.2;
sim_stall = build_bdot_detumble(cfg_stall);
w_stall = squeeze(sim_stall.get('angular_rate_log'));
if size(w_stall, 1) == 3 && size(w_stall, 2) ~= 3
    w_stall = w_stall';
end
results.t_stall_s = sim_stall.tout;
results.w_stall_deg_s = rad2deg(vecnorm(w_stall, 2, 2));
results.stall_51p6_end_deg_s = results.w_stall_deg_s(end);

cfg_detumble = struct();
cfg_detumble.use_fixed_field = 0;
cfg_detumble.inclination_deg = 51.6;
cfg_detumble.stop_time_s = 5400;
cfg_detumble.sample_time_s = 0.2;
sim_detumble = build_bdot_detumble(cfg_detumble);
w_det = squeeze(sim_detumble.get('angular_rate_log'));
if size(w_det, 1) == 3 && size(w_det, 2) ~= 3
    w_det = w_det';
end
t_det = sim_detumble.tout;
w_det_deg = rad2deg(vecnorm(w_det, 2, 2));
idx_below = find(w_det_deg < 1.0, 1, 'first');
results.t_det_s = t_det;
results.w_det_deg_s = w_det_deg;
results.detumble_51p6_end_deg_s = w_det_deg(end);
if isempty(idx_below)
    results.detumble_51p6_t1_min = inf;
else
    results.detumble_51p6_t1_min = t_det(idx_below) / 60;
end
results.detumble_gate_pass = (w_det_deg(end) < 1.0) && (results.detumble_51p6_t1_min < 90);

table_specs = [
    51.6, 4e5;
    51.6, 1e4;
    51.6, 6e3;
    97.4, 4e5;
    97.4, 1e4;
    97.4, 4e3;
    30.0, 6e3
];
n_tab = size(table_specs, 1);
table_rate_90_deg_s = zeros(n_tab, 1);
table_t1_min = zeros(n_tab, 1);
starts_att = [1 0 0 0; 0 1 0 0; 0 0 1 0; 0 0 0 1; 0.5 0.5 0.5 0.5; 0.7071 0.7071 0 0; 0.7071 0 0.7071 0; 0.5 -0.5 0.5 -0.5];
starts_raan = [0, 45, 90, 135, 180, 225, 270, 315];
starts_u0 = [0, 90, 180, 270, 45, 135, 225, 315];
for r_idx = 1:n_tab
    inc_d = table_specs(r_idx, 1);
    k_val = table_specs(r_idx, 2);
    worst_r90 = 0;
    worst_t1 = 0;
    for s_idx = 1:8
        [r90, t1m] = fast_dipole_detumble_case(inc_d, k_val, starts_att(s_idx, :)', starts_raan(s_idx), starts_u0(s_idx));
        worst_r90 = max(worst_r90, r90);
        worst_t1 = max(worst_t1, t1m);
    end
    table_rate_90_deg_s(r_idx) = worst_r90;
    table_t1_min(r_idx) = worst_t1;
end
results.table_specs = table_specs;
results.table_rate_90_deg_s = table_rate_90_deg_s;
results.table_t1_min = table_t1_min;
results.table_gate_pass = (table_rate_90_deg_s(1) > 20.0) && (table_rate_90_deg_s(4) > 20.0) && ...
    (table_rate_90_deg_s(3) < 1.5) && (table_rate_90_deg_s(6) < 1.5) && (table_t1_min(7) > 90.0);

cfg_nadir_abs = struct();
cfg_nadir_abs.use_relative_damping = 0;
cfg_nadir_abs.desat_gain = 0;
cfg_nadir_abs.initial_quaternion = [1; 0; 0; 0];
cfg_nadir_abs.initial_rates_rad_s = [0; 1.1e-3; 0];
cfg_nadir_abs.initial_wheel_speed_rad_s = [0; 0; 0];
cfg_nadir_abs.stop_time_s = 1500;
sim_nadir_abs = build_adcs_nadir(cfg_nadir_abs);
err_abs_vec = squeeze(sim_nadir_abs.get('Err_Deg_Log'));
results.t_nadir_abs_s = sim_nadir_abs.tout;
results.err_nadir_abs_deg = err_abs_vec;
results.nadir_abs_steady_deg = mean(err_abs_vec(end - 2000:end));
results.nadir_abs_analytic_deg = 2 * asind(8e-3 * 1.1e-3 / 5e-4);

cfg_nadir_rel = struct();
cfg_nadir_rel.use_relative_damping = 1;
cfg_nadir_rel.desat_gain = 2e-3;
cfg_nadir_rel.stop_time_s = 4000;
sim_nadir_rel = build_adcs_nadir(cfg_nadir_rel);
err_rel_vec = squeeze(sim_nadir_rel.get('Err_Deg_Log'));
om_rel_vec = squeeze(sim_nadir_rel.get('Om_Log'));
if size(om_rel_vec, 1) == 3 && size(om_rel_vec, 2) ~= 3
    om_rel_vec = om_rel_vec';
end
results.t_nadir_rel_s = sim_nadir_rel.tout;
results.err_nadir_rel_deg = err_rel_vec;
results.om_nadir_rel_norm = vecnorm(om_rel_vec, 2, 2);
results.nadir_rel_steady_deg = max(err_rel_vec(end - 5000:end));
results.nadir_wheel_start_norm = norm(om_rel_vec(1, :));
results.nadir_wheel_end_norm = norm(om_rel_vec(end, :));
results.nadir_gate_pass = (results.nadir_rel_steady_deg < 0.01) && (abs(results.nadir_abs_steady_deg - results.nadir_abs_analytic_deg) < 0.05) && (results.nadir_wheel_end_norm < 0.1 * results.nadir_wheel_start_norm);

sim_rwa = build_rwa_pointing(struct());
w_rwa = squeeze(sim_rwa.get('W_Log'));
om_rwa = squeeze(sim_rwa.get('Om_Log'));
if size(w_rwa, 1) == 3 && size(w_rwa, 2) ~= 3
    w_rwa = w_rwa';
end
if size(om_rwa, 1) == 3 && size(om_rwa, 2) ~= 3
    om_rwa = om_rwa';
end
q_rwa = squeeze(sim_rwa.get('Q_Log'));
if size(q_rwa, 1) == 4 && size(q_rwa, 2) ~= 4
    q_rwa = q_rwa';
end
J_b = diag([0.002, 0.002, 0.002]);
J_w = diag([1e-5, 1e-5, 1e-5]);
H_i_start = quaternion_to_dcm_body_from_inertial(q_rwa(1, :)')' * (J_b * w_rwa(1, :)' + J_w * om_rwa(1, :)');
H_i_end = quaternion_to_dcm_body_from_inertial(q_rwa(end, :)')' * (J_b * w_rwa(end, :)' + J_w * om_rwa(end, :)');
results.rwa_momentum_drift = norm(H_i_end - H_i_start) / norm(H_i_start);
results.rwa_gate_pass = results.rwa_momentum_drift < 1e-6;

save(fullfile(data_dir, 'part1_results.mat'), 'results');

fprintf('=== PART 1 VERIFICATION GATES ===\n');
fprintf('Gate 1A (Fixed-field reproduction): sim=%.6f vs exact=%.6f rad/s -> PASS=%d\n', ...
    results.fixed_wend_rad_s, results.fixed_expected_rad_s, results.fixed_gate_pass);
fprintf('Gate 1B (Fixed B-cross detumble, 51.6 deg, AG2012 gain): end=%.4f deg/s, t<1deg/s=%.1f min (k=4e5 end=%.2f deg/s) -> PASS=%d\n', ...
    results.detumble_51p6_end_deg_s, results.detumble_51p6_t1_min, results.stall_51p6_end_deg_s, results.detumble_gate_pass);
fprintf('Gate 1B-Table (7-case tilted dipole worst of 8 starts) -> PASS=%d\n', results.table_gate_pass);
for r_idx = 1:n_tab
    fprintf('   inc=%4.1f deg, k=%7.0f: rate@90m=%6.2f deg/s, t<1deg/s=%6.1f min\n', ...
        table_specs(r_idx, 1), table_specs(r_idx, 2), table_rate_90_deg_s(r_idx), table_t1_min(r_idx));
end
fprintf('Gate 1C (Nadir pointing): abs_err=%.4f deg (analytic %.4f), rel_err=%.6f deg, wheel %.2f->%.4f rad/s -> PASS=%d\n', ...
    results.nadir_abs_steady_deg, results.nadir_abs_analytic_deg, results.nadir_rel_steady_deg, ...
    results.nadir_wheel_start_norm, results.nadir_wheel_end_norm, results.nadir_gate_pass);
fprintf('Gate 1D (RWA momentum conservation): rel_drift=%.3e -> PASS=%d\n', ...
    results.rwa_momentum_drift, results.rwa_gate_pass);
end

function [rate_90_deg_s, t1_min] = fast_dipole_detumble_case(inc_deg, k_gain, q0, raan_deg, u0_deg)
mu_e = 3.986004418e14;
r_orb = 6371e3 + 500e3;
n_orb = sqrt(mu_e / (r_orb ^ 3));
inc_rad = deg2rad(inc_deg);
raan_rad = deg2rad(raan_deg);
u0_rad = deg2rad(u0_deg);
J_scalar = 0.002;
m_lim = 0.2;
dt = 1.0;
T_max = 12 * 3600;
N = round(T_max / dt);
q = q0 / norm(q0);
w = [0.5; -0.5; 0.2];
rate_90_deg_s = NaN;
t1_min = 720.0;
found_t1 = false;
for k = 0:N
    t = k * dt;
    wn_deg = rad2deg(norm(w));
    if k == 5400
        rate_90_deg_s = wn_deg;
    end
    if ~found_t1 && wn_deg < 1.0
        t1_min = t / 60.0;
        found_t1 = true;
    end
    if found_t1 && k >= 5400
        break;
    end
    if k == N
        break;
    end
    [dq1, dw1] = dipole_rhs(t, q, w, r_orb, n_orb, inc_rad, raan_rad, u0_rad, J_scalar, k_gain, m_lim);
    [dq2, dw2] = dipole_rhs(t+0.5*dt, q+0.5*dt*dq1, w+0.5*dt*dw1, r_orb, n_orb, inc_rad, raan_rad, u0_rad, J_scalar, k_gain, m_lim);
    [dq3, dw3] = dipole_rhs(t+0.5*dt, q+0.5*dt*dq2, w+0.5*dt*dw2, r_orb, n_orb, inc_rad, raan_rad, u0_rad, J_scalar, k_gain, m_lim);
    [dq4, dw4] = dipole_rhs(t+dt, q+dt*dq3, w+dt*dw3, r_orb, n_orb, inc_rad, raan_rad, u0_rad, J_scalar, k_gain, m_lim);
    q = q + (dt/6) * (dq1 + 2*dq2 + 2*dq3 + dq4);
    q = q / norm(q);
    w = w + (dt/6) * (dw1 + 2*dw2 + 2*dw3 + dw4);
end
end

function [dq, dw] = dipole_rhs(t, q, w, r_orb, n_orb, inc_rad, raan_rad, u0_rad, J_scalar, k_gain, m_lim)
q = q / norm(q);
b_eci = tilted_dipole_field_eci(t, r_orb, n_orb, inc_rad, raan_rad, u0_rad, deg2rad(11.5), 7.2921159e-5, 7.94e15);
b_body = quaternion_to_dcm_body_from_inertial(q) * b_eci;
m_cmd = -k_gain * cross(b_body, w);
m_act = max(min(m_cmd, m_lim), -m_lim);
tau = cross(m_act, b_body);
dq = quaternion_kinematics(q, w);
dw = tau / J_scalar;
end
