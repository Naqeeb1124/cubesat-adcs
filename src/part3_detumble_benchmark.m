function res = part3_detumble_benchmark(num_mc)
if nargin < 1
    num_mc = 200;
end
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
run('C:\Users\PC\tools\setup_tools.m');
data_dir = fullfile(repo_root, 'data');
if ~exist(data_dir, 'dir')
    mkdir(data_dir);
end

base_cfg = cubesat_default_config();
[g_mat, h_mat] = igrf13_coeffs_2025();

rng(202602, 'twister');
mc_cases = cell(num_mc, 1);
for k = 1:num_mc
    c = struct();
    c.rng_seed = 1000 + k;
    c.inclination_deg = 45.0 + 53.0 * rand();
    c.raan_deg = 360.0 * rand();
    c.arg_lat_deg = 360.0 * rand();
    c.sun_ecliptic_lon_rad = 2 * pi * rand();
    qr = randn(4, 1); c.q0 = qr / norm(qr);
    w_mag = deg2rad(15.0 + 45.0 * rand());
    wd = randn(3, 1); wd = wd / norm(wd);
    c.w0 = w_mag * wd;
    j_scale = 0.90 + 0.20 * rand(3, 1);
    c.J_b = base_cfg.inertia_body;
    c.J_b(1, 1) = c.J_b(1, 1) * j_scale(1);
    c.J_b(2, 2) = c.J_b(2, 2) * j_scale(2);
    c.J_b(3, 3) = c.J_b(3, 3) * j_scale(3);
    md = randn(3, 1); md = md / norm(md);
    c.m_res = (0.5e-3 + 1.5e-3 * rand()) * md;
    c.gyro_bias = deg2rad(0.05) * randn(3, 1);
    c.mag_bias = 25e-9 * randn(3, 1);
    mc_cases{k} = c;
end

law_names = {'AG2012_Bcross', 'Invernizzi_Lovera_2020', 'Willis_2024_NonMonotonic', 'QuestionA_Floquet_MJ', 'QuestionA_Gated_Pulsed'};
n_laws = numel(law_names);
t_det_min = nan(num_mc, n_laws);
end_rate_deg = zeros(num_mc, n_laws);
energy_am2s = zeros(num_mc, n_laws);

pool = gcp('nocreate');
if isempty(pool)
    parpool('local', 4);
end

parfor k = 1:num_mc
    c = mc_cases{k};
    t_row = nan(1, n_laws);
    w_row = zeros(1, n_laws);
    e_row = zeros(1, n_laws);
    for lid = 1:n_laws
        [td, wr, en] = run_detumble_law(c, lid, base_cfg, g_mat, h_mat);
        t_row(lid) = td;
        w_row(lid) = wr;
        e_row(lid) = en;
    end
    t_det_min(k, :) = t_row;
    end_rate_deg(k, :) = w_row;
    energy_am2s(k, :) = e_row;
end

res = struct();
res.law_names = law_names;
res.num_mc = num_mc;
res.t_det_min = t_det_min;
res.end_rate_deg = end_rate_deg;
res.energy_am2s = energy_am2s;

fprintf('=== PART 3 BASELINE #2: 5 DETUMBLING LAWS ON IDENTICAL %d MONTE CARLO CASES ===\n', num_mc);
fprintf('  %-26s | %8s | %8s | %8s | %8s | %10s | %9s\n', 'Law', 'Succ%', 'Med(min)', 'Mean(m)', 'P95(min)', 'End(deg/s)', 'Mean E');
for lid = 1:n_laws
    v = t_det_min(:, lid);
    ok = ~isnan(v);
    fprintf('  %-26s | %7.1f%% | %8.2f | %8.2f | %8.2f | %10.4f | %9.2f\n', ...
        law_names{lid}, 100 * mean(ok), median(v(ok)), mean(v(ok)), prctile(v(ok), 95), ...
        median(end_rate_deg(:, lid)), mean(energy_am2s(:, lid)));
end

ocp_cases = [
    51.6, 0,   0.5, -0.5, 0.2;
    51.6, 90,  0.5, -0.5, 0.2;
    97.4, 0,   0.5, -0.5, 0.2;
    97.4, 90,  0.5, -0.5, 0.2;
    30.0, 0,   0.5, -0.5, 0.2;
    30.0, 90,  0.5, -0.5, 0.2
];
n_ocp = size(ocp_cases, 1);
ocp_t_min_l2 = zeros(n_ocp, 1);
ocp_t_min_linf = zeros(n_ocp, 1);
ocp_t_ag = zeros(n_ocp, 1);
ocp_t_willis = zeros(n_ocp, 1);
ocp_t_qa = zeros(n_ocp, 1);

for ic = 1:n_ocp
    inc_d = ocp_cases(ic, 1);
    raan_d = ocp_cases(ic, 2);
    w0_v = ocp_cases(ic, 3:5)';
    ocp_t_min_l2(ic) = solve_min_time_ocp(inc_d, raan_d, w0_v, base_cfg.inertia_body, 0.20, base_cfg, g_mat, h_mat);
    ocp_t_min_linf(ic) = solve_min_time_ocp(inc_d, raan_d, w0_v, base_cfg.inertia_body, 0.20 * sqrt(3), base_cfg, g_mat, h_mat);

    c_o = struct('rng_seed', 99, 'inclination_deg', inc_d, 'raan_deg', raan_d, 'arg_lat_deg', 0, ...
        'sun_ecliptic_lon_rad', 0.5, 'q0', [1;0;0;0], 'w0', w0_v, 'J_b', base_cfg.inertia_body, ...
        'm_res', [0;0;0], 'gyro_bias', [0;0;0], 'mag_bias', [0;0;0]);
    base_ideal = base_cfg;
    base_ideal.enable_disturbances = 0;
    base_ideal.enable_sensor_errors = 0;
    base_ideal.enable_mtq_blanking = 0;
    [ocp_t_ag(ic), ~, ~] = run_detumble_law(c_o, 1, base_ideal, g_mat, h_mat);
    [ocp_t_willis(ic), ~, ~] = run_detumble_law(c_o, 3, base_ideal, g_mat, h_mat);
    [ocp_t_qa(ic), ~, ~] = run_detumble_law(c_o, 4, base_ideal, g_mat, h_mat);
end

res.ocp_cases = ocp_cases;
res.ocp_t_min_l2_min = ocp_t_min_l2;
res.ocp_t_min_linf_min = ocp_t_min_linf;
res.ocp_t_ag_min = ocp_t_ag;
res.ocp_t_willis_min = ocp_t_willis;
res.ocp_t_qa_min = ocp_t_qa;

fprintf('\n=== MINIMUM-TIME OPTIMAL CONTROL BENCHMARK (CasADi/IPOPT vs PRACTICAL LAWS) ===\n');
fprintf('  %5s | %5s | %11s | %11s | %9s | %9s | %9s\n', 'Inc', 'RAAN', 'Tmin(sqrt3)', 'Tmin(L2)', 'AG2012', 'Willis24', 'QA_Floq');
for ic = 1:n_ocp
    fprintf('  %5.1f | %5.0f | %11.2f | %11.2f | %9.2f | %9.2f | %9.2f\n', ...
        ocp_cases(ic,1), ocp_cases(ic,2), ocp_t_min_linf(ic), ocp_t_min_l2(ic), ocp_t_ag(ic), ocp_t_willis(ic), ocp_t_qa(ic));
end

save(fullfile(data_dir, 'part3_detumble_benchmark.mat'), 'res');
end

function [t_det_min, end_rate_deg, energy_am2s] = run_detumble_law(c, law_id, cfg, g_mat, h_mat)
mu_e = cfg.mu_earth;
r_orb = cfg.radius_earth_mean + cfg.altitude_m;
inc_rad = deg2rad(c.inclination_deg);
raan_rad = deg2rad(c.raan_deg);
u0_rad = deg2rad(c.arg_lat_deg);
n_orb = sqrt(mu_e / (r_orb ^ 3));
T_orb = 2 * pi / n_orb;

b_sq_vals = zeros(90, 1);
b_unit_orb = zeros(3, 91);
dt_o = T_orb / 90;
for j = 0:90
    tk = j * dt_o;
    [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, raan_rad, 0, u0_rad + n_orb * tk, mu_e);
    bv = igrf13_field_eci(rk, cfg.earth_rot_rate * tk, g_mat, h_mat);
    b_unit_orb(:, j + 1) = bv / norm(bv);
    if j < 90
        b_sq_vals(j + 1) = dot(bv, bv);
    end
end
b_rms_sq = mean(b_sq_vals);
w_rms_field = sqrt(mean(vecnorm(diff(b_unit_orb, 1, 2) / dt_o, 2, 1) .^ 2));
M_P_orb = zeros(3, 3);
for j = 1:90
    bj = b_unit_orb(:, j);
    M_P_orb = M_P_orb + (eye(3) - bj * bj') / 90;
end
mu_min_orb = max(0.05, min(eig(M_P_orb)));
j_min = min(eig(c.J_b));
duty = 1.0;
if cfg.enable_mtq_blanking > 0.5
    duty = (cfg.mtq_cycle_period_s - cfg.mtq_blank_window_s) / cfg.mtq_cycle_period_s;
end
k_ag = avanzini_giulietti_gain(n_orb, inc_rad, j_min, b_rms_sq) / duty;
kappa_spec = (sqrt(2.0 / mu_min_orb) * w_rms_field) / duty;

dt = 0.5;
T_sim = 9000;
N = round(T_sim / dt);
q = c.q0;
w = c.w0;
J_b = c.J_b;
J_inv = inv(J_b);
[r_eci, v_eci] = kepler_to_eci(r_orb, 0, inc_rad, raan_rad, 0, u0_rad, mu_e);

rng(c.rng_seed + 17 * law_id, 'twister');
t_det = NaN;
hold_s = 0;
energy_am2s = 0;
b_meas_hold = zeros(3, 1);
dt_pred = 600.0;

for k = 0:N
    t = k * dt;
    gmst = cfg.earth_rot_rate * t;
    b_eci = igrf13_field_eci(r_eci, gmst, g_mat, h_mat);
    R_bi = quaternion_to_dcm_body_from_inertial(q);
    b_body = R_bi * b_eci;

    is_blank = (cfg.enable_mtq_blanking > 0.5) && (mod(k, 2) == 0) && (mod(t, 1.0) < 0.15);
    if mod(k, 2) == 0 || norm(b_meas_hold) < 1e-12
        if cfg.enable_sensor_errors > 0.5
            b_meas_hold = b_body + c.mag_bias + cfg.mag_noise_std_t * randn(3, 1);
        else
            b_meas_hold = b_body;
        end
    end
    b_m = b_meas_hold;
    if cfg.enable_sensor_errors > 0.5
        w_m = w + c.gyro_bias + (cfg.gyro_arw_rad_s_sqrthz / sqrt(dt)) * randn(3, 1);
    else
        w_m = w;
    end
    h_b = J_b * w_m;
    b_sq = max(dot(b_m, b_m), 1e-16);

    if law_id == 1
        m_cmd = -k_ag * cross(b_m, w_m);
    elseif law_id == 2
        h_n = norm(h_b);
        b_n = sqrt(b_sq);
        align = abs(dot(b_m, h_b)) / (b_n * (h_n + 1e-8));
        k_proj = (3.5 * kappa_spec) * exp(-4.0 * align);
        m_cmd = -(k_proj / b_sq) * cross(b_m, h_b);
    elseif law_id == 3
        [r_f, ~] = kepler_to_eci(r_orb, 0, inc_rad, raan_rad, 0, u0_rad + n_orb * (t + dt_pred), mu_e);
        b_eci_f = igrf13_field_eci(r_f, cfg.earth_rot_rate * (t + dt_pred), g_mat, h_mat);
        b1 = b_m / sqrt(b_sq);
        b2 = (R_bi * b_eci_f) / norm(b_eci_f);
        S1 = skew3(b1);
        S2 = skew3(b2);
        b_bar = [S1; S2];
        Z = [eye(3), zeros(3, 3); zeros(3, 3), zeros(3, 3)];
        alpha_w = 100.0;
        Q1 = Z * (b_bar * b_bar') * Z;
        Q2 = alpha_w * (b_bar * b_bar');
        q1 = -Z * (b_bar * h_b);
        q2 = -alpha_w * (b_bar * h_b);
        mu_bar = (eye(6) + Q1 + Q2) \ (q1 + q2);
        m_cmd = cfg.dipole_limit_am2 * tanh(3.5e3 * mu_bar(1:3));
    elseif law_id == 4
        m_cmd = -(kappa_spec / b_sq) * cross(b_m, h_b);
    else
        h_n = norm(h_b);
        b_n = sqrt(b_sq);
        align = abs(dot(b_m, h_b)) / (b_n * max(h_n, 1e-9));
        if align > cosd(25.0)
            m_cmd = zeros(3, 1);
        else
            m_cmd = -(2.5 * kappa_spec / b_sq) * cross(b_m, h_b);
        end
    end

    if is_blank
        m_act = zeros(3, 1);
    else
        m_act = max(min(m_cmd, cfg.dipole_limit_am2), -cfg.dipole_limit_am2);
    end
    energy_am2s = energy_am2s + dot(m_act, m_act) * dt;
    tau_mag = cross(m_act, b_body);
    if cfg.enable_disturbances > 0.5
        [sun_eci, in_ec] = sun_ephemeris_and_eclipse(r_eci, t, c.sun_ecliptic_lon_rad, cfg.radius_earth_mean);
        [tau_d, ~, ~, ~, ~] = disturbance_torques_body(r_eci, v_eci, R_bi, b_body, sun_eci, in_ec, J_b, mu_e, cfg.radius_earth_mean, cfg.earth_rot_rate, c.m_res, cfg.cp_minus_cg_m, cfg.side_length_m, cfg.drag_coeff, cfg.reflectivity_coeff, cfg.srp_pressure_pa);
    else
        tau_d = zeros(3, 1);
    end

    if rad2deg(norm(w)) < 1.0
        hold_s = hold_s + dt;
        if isnan(t_det) && hold_s >= 30.0
            t_det = t - 30.0;
        end
    else
        hold_s = 0;
    end

    if k == N
        break;
    end

    tau_tot = tau_mag + tau_d;
    [dr1, dv1, dq1, dw1] = step_rhs(r_eci, v_eci, q, w, tau_tot, J_b, J_inv, cfg);
    [dr2, dv2, dq2, dw2] = step_rhs(r_eci+0.5*dt*dr1, v_eci+0.5*dt*dv1, q+0.5*dt*dq1, w+0.5*dt*dw1, tau_tot, J_b, J_inv, cfg);
    [dr3, dv3, dq3, dw3] = step_rhs(r_eci+0.5*dt*dr2, v_eci+0.5*dt*dv2, q+0.5*dt*dq2, w+0.5*dt*dw2, tau_tot, J_b, J_inv, cfg);
    [dr4, dv4, dq4, dw4] = step_rhs(r_eci+dt*dr3, v_eci+dt*dv3, q+dt*dq3, w+dt*dw3, tau_tot, J_b, J_inv, cfg);
    r_eci = r_eci + (dt/6)*(dr1 + 2*dr2 + 2*dr3 + dr4);
    v_eci = v_eci + (dt/6)*(dv1 + 2*dv2 + 2*dv3 + dv4);
    q = q + (dt/6)*(dq1 + 2*dq2 + 2*dq3 + dq4); q = q / norm(q);
    w = w + (dt/6)*(dw1 + 2*dw2 + 2*dw3 + dw4);
end

t_det_min = t_det / 60;
end_rate_deg = rad2deg(norm(w));
end

function t_min = solve_min_time_ocp(inc_deg, raan_deg, w0, J_b, m_lim_l2, cfg, g_mat, h_mat)
import casadi.*
mu_e = cfg.mu_earth;
r_orb = cfg.radius_earth_mean + cfg.altitude_m;
n_orb = sqrt(mu_e / (r_orb ^ 3));
inc_rad = deg2rad(inc_deg);
raan_rad = deg2rad(raan_deg);
H0 = J_b * w0;
H_tol = min(eig(J_b)) * deg2rad(1.0);

N = 60;
t_lo = 60.0;
t_hi = 4500.0;
for iter = 1:14
    t_mid = 0.5 * (t_lo + t_hi);
    dt = t_mid / N;
    B_seq = zeros(3, N);
    for k = 1:N
        tk = (k - 0.5) * dt;
        [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, raan_rad, 0, n_orb * tk, mu_e);
        B_seq(:, k) = igrf13_field_eci(rk, cfg.earth_rot_rate * tk, g_mat, h_mat);
    end
    opti = Opti();
    H = opti.variable(3, N + 1);
    M = opti.variable(3, N);
    opti.subject_to(H(:, 1) == H0);
    for k = 1:N
        bk = B_seq(:, k);
        tau_k = [M(2, k)*bk(3) - M(3, k)*bk(2); M(3, k)*bk(1) - M(1, k)*bk(3); M(1, k)*bk(2) - M(2, k)*bk(1)];
        opti.subject_to(H(:, k + 1) == H(:, k) + dt * tau_k);
        opti.subject_to(M(1, k)^2 + M(2, k)^2 + M(3, k)^2 <= m_lim_l2^2);
    end
    opti.minimize(dot(H(:, N + 1), H(:, N + 1)));
    opti.solver('ipopt', struct('print_time', false), struct('print_level', 0, 'sb', 'yes', 'max_iter', 150));
    sol = opti.solve();
    H_end = norm(sol.value(H(:, N + 1)));
    if H_end <= H_tol
        t_hi = t_mid;
    else
        t_lo = t_mid;
    end
end
t_min = t_hi / 60.0;
end

function [dr, dv, dq, dw] = step_rhs(r_eci, v_eci, q, w, tau, J_b, J_inv, cfg)
q = q / norm(q);
dr = v_eci;
dv = orbit_j2_accel_eci(r_eci, cfg.mu_earth, cfg.radius_earth_eq, cfg.j2_earth, cfg.enable_j2);
dq = quaternion_kinematics(q, w);
dw = J_inv * (tau - cross(w, J_b * w));
end

function S = skew3(v)
S = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0];
end
