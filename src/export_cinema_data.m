function cinema = export_cinema_data()
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
data_dir = fullfile(repo_root, 'data');
if ~exist(data_dir, 'dir')
    mkdir(data_dir);
end

mu_e = 3.986004418e14;
r_e = 6371e3;
r_orb = r_e + 500e3;
n_orb = sqrt(mu_e / (r_orb ^ 3));
inc_516 = deg2rad(51.6);
J_iso = 0.002 * eye(3);
w0_s1 = [0.5; -0.5; 0.2];
q0_s1 = [1; 0; 0; 0];
k_ag_516 = avanzini_giulietti_gain(n_orb, inc_516, 0.002, (3.2e-5)^2);

t_w1a = linspace(0.0, 8.0, 241)';
t_w1b = linspace(2700.0, 2706.0, 181)';
t_w1c = linspace(5340.0, 5346.0, 181)';
t_s1_all = unique([t_w1a; linspace(10, 2690, 140)'; t_w1b; linspace(2720, 5330, 140)'; t_w1c]);

s1_orig = sim_s1_exact(t_s1_all, q0_s1, w0_s1, J_iso, 4e5, 0.2, 1, r_orb, n_orb, inc_516);
s1_fix = sim_s1_exact(t_s1_all, q0_s1, w0_s1, J_iso, k_ag_516, 0.2, 0, r_orb, n_orb, inc_516);

cinema = struct();
cinema.meta = struct('earth_radius_km', 6371.0, 'altitude_km', 500.0, 'fps', 60);

cinema.scene1 = struct();
cinema.scene1.summary_t = linspace(0, 5400, 361)';
cinema.scene1.summary_w_orig = interp1(t_s1_all, s1_orig.w_norm_deg_s, cinema.scene1.summary_t);
cinema.scene1.summary_w_fix = interp1(t_s1_all, s1_fix.w_norm_deg_s, cinema.scene1.summary_t);
cinema.scene1.summary_align_orig = interp1(t_s1_all, s1_orig.align_hb, cinema.scene1.summary_t);
cinema.scene1.summary_align_fix = interp1(t_s1_all, s1_fix.align_hb, cinema.scene1.summary_t);

cinema.scene1.winA = slice_s1(t_s1_all, s1_orig, s1_fix, t_w1a, 'T = 0:00 (Initial Tumble)', '2.0x');
cinema.scene1.winB = slice_s1(t_s1_all, s1_orig, s1_fix, t_w1b, 'T = 45:00 (Mid-Orbit)', '2.0x');
cinema.scene1.winC = slice_s1(t_s1_all, s1_orig, s1_fix, t_w1c, 'T = 89:00 (1 Orbit Later)', '2.0x');

cfg_s2 = struct();
cfg_s2.stop_time_s = 15000;
cfg_s2.sample_time_s = 0.1;
cfg_s2.inclination_deg = 51.6;
cfg_s2.raan_deg = 0.0;
cfg_s2.arg_lat_deg = 15.0;
cfg_s2.sun_ecliptic_lon_rad = 0.0;
cfg_s2.initial_quaternion = [0.85; 0.30; -0.35; 0.255];
cfg_s2.initial_quaternion = cfg_s2.initial_quaternion / norm(cfg_s2.initial_quaternion);
cfg_s2.initial_rates_rad_s = [0.22; -0.18; 0.12];
cfg_s2.initial_wheel_speed_rad_s = [0; 0; 0];
cfg_s2.residual_dipole_am2 = [0.018; -0.014; 0.011];
cfg_s2.desat_rate_gain = 1.5e-2;
out_s2 = simulate_realistic_adcs(cfg_s2, true);
cfg_full = cubesat_default_config();

t_s2 = out_s2.t;
m_s2 = out_s2.mode;
idx_m2 = find(m_s2 == 2, 1, 'first');
idx_m3 = find(m_s2 == 3, 1, 'first');
if isempty(idx_m3)
    [~, idx_m3] = max(max(abs(out_s2.om_wheel), [], 2));
end
idx_ec3 = find((t_s2 > t_s2(idx_m3)) & (out_s2.in_eclipse > 0.5), 1, 'first');
if isempty(idx_ec3)
    idx_ec3 = find((t_s2 > t_s2(idx_m2)) & (out_s2.in_eclipse > 0.5), 1, 'first');
end

t_m2_start = t_s2(idx_m2);
t_m3_start = t_s2(idx_m3);
t_ec_start = t_s2(idx_ec3);

t_2a = linspace(0.0, 7.0, 211)';
t_2b = linspace(max(0, t_m2_start - 10.0), min(t_s2(end), t_m2_start + 55.0), 211)';
t_2c = linspace(max(0, t_m3_start - 60.0), min(t_s2(end), t_m3_start + 1080.0), 211)';
t_2d = linspace(max(0, t_ec_start - 550.0), min(t_s2(end), t_ec_start + 550.0), 211)';

cinema.scene2 = struct();
idx_sum = unique(round(linspace(1, numel(t_s2), 450)));
cinema.scene2.summary_t = t_s2(idx_sum);
cinema.scene2.summary_w = rad2deg(vecnorm(out_s2.w_true(idx_sum, :), 2, 2));
cinema.scene2.summary_err_est = out_s2.err_est_deg(idx_sum);
cinema.scene2.summary_err_true = out_s2.err_true_deg(idx_sum);
cinema.scene2.summary_wheel_max = max(abs(out_s2.om_wheel(idx_sum, :)), [], 2) * (60 / (2 * pi));
cinema.scene2.summary_eclipse = out_s2.in_eclipse(idx_sum);
cinema.scene2.summary_mode = out_s2.mode(idx_sum);
cinema.scene2.orbit_track_km = out_s2.r_eci(unique(round(linspace(1, find(t_s2 >= 5700, 1, 'first'), 240))), :) / 1000.0;

cinema.scene2.chA = slice_s2(out_s2, t_2a, cfg_full, 'Phase 1: Detumbling (2x Real-Time)', '2.0x');
cinema.scene2.chB = slice_s2(out_s2, t_2b, cfg_full, 'Phase 2: Stateflow Switch to Nadir Pointing', '18x');
cinema.scene2.chC = slice_s2(out_s2, t_2c, cfg_full, 'Phase 3: Active Wheel Desaturation (Mode 3)', '325x (Nadir Locked)');
cinema.scene2.chD = slice_s2(out_s2, t_2d, cfg_full, 'Phase 4: Earth Eclipse Passage (MEKF Hold)', '315x (Nadir Locked)');

anim_prev = load(fullfile(data_dir, 'animation_scenes.mat'));
cinema.scene3 = struct();
cinema.scene3.sphere_demo = anim_prev.anim.scene3.sphere_demo;
cinema.scene3.phase_gamma = anim_prev.anim.scene3.phase_gamma;
cinema.scene3.phase_planar = anim_prev.anim.scene3.phase_planar;
cinema.scene3.phase_constkg = anim_prev.anim.scene3.phase_constkg;
cinema.scene3.phase_star = anim_prev.anim.scene3.phase_star;

save(fullfile(data_dir, 'cinema_scenes.mat'), 'cinema');
json_str = jsonencode(cinema);
fid = fopen(fullfile(data_dir, 'cinema_scenes.json'), 'w');
fwrite(fid, json_str, 'char');
fclose(fid);
fprintf('Exported cinema_scenes.json (%.2f MB): Mode2@%.1fm, Mode3@%.1fm, Eclipse@%.1fm\n', ...
    numel(json_str)/1e6, t_m2_start/60, t_m3_start/60, t_ec_start/60);
end

function w = slice_s1(t_all, s_orig, s_fix, t_win, label_str, speed_str)
[~, idx] = ismembertol(t_win, t_all, 1e-7);
w = struct();
w.label = label_str;
w.speed_label = speed_str;
w.t_s = t_all(idx);
w.b_fixed_eci_uT = s_orig.b_eci_uT(idx, :);
w.b_dipole_eci_uT = s_fix.b_eci_uT(idx, :);
w.q_orig = s_orig.q(idx, :);
w.w_orig_deg_s = s_orig.w_norm_deg_s(idx);
w.H_orig_eci = s_orig.H_eci(idx, :);
w.m_orig_eci = s_orig.m_eci(idx, :);
w.tau_orig_eci = s_orig.tau_eci(idx, :);
w.q_fix = s_fix.q(idx, :);
w.w_fix_deg_s = s_fix.w_norm_deg_s(idx);
w.H_fix_eci = s_fix.H_eci(idx, :);
w.m_fix_eci = s_fix.m_eci(idx, :);
w.tau_fix_eci = s_fix.tau_eci(idx, :);
end

function ch = slice_s2(out_s2, t_win, cfg_full, label_str, speed_str)
t_all = out_s2.t;
J_b = cfg_full.inertia_body;
J_w = cfg_full.wheel_inertia;
n = numel(t_win);
ch = struct();
ch.label = label_str;
ch.speed_label = speed_str;
ch.t_s = t_win;
ch.r_eci_km = zeros(n, 3);
ch.sun_eci = zeros(n, 3);
ch.in_eclipse = zeros(n, 1);
ch.b_eci_uT = zeros(n, 3);
ch.q = zeros(n, 4);
ch.w_norm_deg_s = zeros(n, 1);
ch.H_eci = zeros(n, 3);
ch.m_eci = zeros(n, 3);
ch.tau_eci = zeros(n, 3);
ch.om_wheel_rpm = zeros(n, 3);
ch.err_est_deg = zeros(n, 1);
ch.err_true_deg = zeros(n, 1);
ch.mode = zeros(n, 1);

for k = 1:n
    tk = t_win(k);
    i1 = find(t_all >= tk, 1, 'first');
    if isempty(i1)
        i1 = numel(t_all);
    end
    i0 = max(1, i1 - 1);
    if i0 == i1
        a = 0.0;
    else
        a = (tk - t_all(i0)) / max(1e-12, t_all(i1) - t_all(i0));
    end
    q0 = out_s2.q_true(i0, :)';
    q1 = out_s2.q_true(i1, :)';
    if dot(q0, q1) < 0
        q1 = -q1;
    end
    qk = (1 - a) * q0 + a * q1;
    qk = qk / norm(qk);
    rk = ((1 - a) * out_s2.r_eci(i0, :) + a * out_s2.r_eci(i1, :))';
    sk = ((1 - a) * out_s2.sun_eci(i0, :) + a * out_s2.sun_eci(i1, :))';
    sk = sk / norm(sk);
    bk = ((1 - a) * out_s2.b_eci(i0, :) + a * out_s2.b_eci(i1, :))';
    wk = ((1 - a) * out_s2.w_true(i0, :) + a * out_s2.w_true(i1, :))';
    omk = ((1 - a) * out_s2.om_wheel(i0, :) + a * out_s2.om_wheel(i1, :))';
    mk = out_s2.m_act(i0, :)';
    tauk = out_s2.tau_mag(i0, :)';
    R_ib = quaternion_to_dcm_body_from_inertial(qk)';

    ch.r_eci_km(k, :) = (rk / 1000.0)';
    ch.sun_eci(k, :) = sk';
    ch.in_eclipse(k) = out_s2.in_eclipse(i0);
    ch.b_eci_uT(k, :) = (bk * 1e6)';
    ch.q(k, :) = qk';
    ch.w_norm_deg_s(k) = rad2deg(norm(wk));
    ch.H_eci(k, :) = (R_ib * (J_b * wk + J_w * omk))';
    ch.m_eci(k, :) = (R_ib * mk)';
    ch.tau_eci(k, :) = (R_ib * tauk)';
    ch.om_wheel_rpm(k, :) = (omk * (60 / (2 * pi)))';
    ch.err_est_deg(k) = (1 - a) * out_s2.err_est_deg(i0) + a * out_s2.err_est_deg(i1);
    ch.err_true_deg(k) = (1 - a) * out_s2.err_true_deg(i0) + a * out_s2.err_true_deg(i1);
    ch.mode(k) = out_s2.mode(i0);
end
end

function out = sim_s1_exact(t_out, q0, w0, J_b, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad)
J_inv = inv(J_b);
n_out = numel(t_out);
dt_int = 0.025;
out = struct();
out.b_eci_uT = zeros(n_out, 3);
out.q = zeros(n_out, 4);
out.w_norm_deg_s = zeros(n_out, 1);
out.align_hb = zeros(n_out, 1);
out.H_eci = zeros(n_out, 3);
out.m_eci = zeros(n_out, 3);
out.tau_eci = zeros(n_out, 3);

q = q0 / norm(q0);
w = w0;
t_curr = 0.0;
for i = 1:n_out
    t_target = t_out(i);
    while t_curr < t_target - 1e-9
        h = min(dt_int, t_target - t_curr);
        if t_target - t_curr > 2.0
            h = min(0.2, t_target - t_curr);
        end
        [dq1, dw1] = s1_rhs(t_curr, q, w, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        [dq2, dw2] = s1_rhs(t_curr+0.5*h, q+0.5*h*dq1, w+0.5*h*dw1, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        [dq3, dw3] = s1_rhs(t_curr+0.5*h, q+0.5*h*dq2, w+0.5*h*dw2, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        [dq4, dw4] = s1_rhs(t_curr+h, q+h*dq3, w+h*dw3, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        q = q + (h/6)*(dq1 + 2*dq2 + 2*dq3 + dq4); q = q / norm(q);
        w = w + (h/6)*(dw1 + 2*dw2 + 2*dw3 + dw4);
        t_curr = t_curr + h;
    end
    if use_fixed
        b_eci = [2e-5; 0; 4e-5];
    else
        b_eci = tilted_dipole_field_eci(t_target, r_orb, n_orb, inc_rad, 0, 0, deg2rad(11.5), 7.2921159e-5, 7.94e15);
    end
    R_bi = quaternion_to_dcm_body_from_inertial(q);
    R_ib = R_bi';
    b_b = R_bi * b_eci;
    m_b = max(min(-k_gain * cross(b_b, w), m_lim), -m_lim);
    tau_b = cross(m_b, b_b);
    H_i = R_ib * (J_b * w);
    out.b_eci_uT(i, :) = (b_eci * 1e6)';
    out.q(i, :) = q';
    out.w_norm_deg_s(i) = rad2deg(norm(w));
    out.align_hb(i) = abs(dot(H_i, b_eci)) / max(1e-16, norm(H_i) * norm(b_eci));
    out.H_eci(i, :) = H_i';
    out.m_eci(i, :) = (R_ib * m_b)';
    out.tau_eci(i, :) = (R_ib * tau_b)';
end
end

function [dq, dw] = s1_rhs(t, q, w, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad)
q = q / norm(q);
if use_fixed
    b_eci = [2e-5; 0; 4e-5];
else
    b_eci = tilted_dipole_field_eci(t, r_orb, n_orb, inc_rad, 0, 0, deg2rad(11.5), 7.2921159e-5, 7.94e15);
end
b_b = quaternion_to_dcm_body_from_inertial(q) * b_eci;
m_b = max(min(-k_gain * cross(b_b, w), m_lim), -m_lim);
tau_b = cross(m_b, b_b);
dq = quaternion_kinematics(q, w);
dw = J_inv * (tau_b - cross(w, J_b * w));
end
