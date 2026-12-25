function anim = export_animation_data()
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
data_dir = fullfile(repo_root, 'data');
web_dir = fullfile(repo_root, 'web');
if ~exist(data_dir, 'dir')
    mkdir(data_dir);
end
if ~exist(web_dir, 'dir')
    mkdir(web_dir);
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

t_s1_dense = linspace(0, 5400, 541)';
s1_fixed_bug = sim_s1_case(t_s1_dense, q0_s1, w0_s1, J_iso, 4e5, 0.2, 1, r_orb, n_orb, inc_516);
s1_high_gain = sim_s1_case(t_s1_dense, q0_s1, w0_s1, J_iso, 4e5, 0.2, 0, r_orb, n_orb, inc_516);
s1_fixed_law = sim_s1_case(t_s1_dense, q0_s1, w0_s1, J_iso, k_ag_516, 0.2, 0, r_orb, n_orb, inc_516);

scene1 = struct();
scene1.title = 'Scene 1: Original Detumbling Failures vs Tuned Law';
scene1.t_s = t_s1_dense;
scene1.r_eci_km = s1_fixed_law.r_eci_km;
scene1.b_eci_uT = s1_fixed_law.b_eci_uT;
scene1.b_fixed_eci_uT = s1_fixed_bug.b_eci_uT;
scene1.original_fixed_field = strip_orbit_fields(s1_fixed_bug);
scene1.original_high_gain = strip_orbit_fields(s1_high_gain);
scene1.fixed_ag2012 = strip_orbit_fields(s1_fixed_law);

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
J_s2 = cfg_full.inertia_body;
J_w_s2 = cfg_full.wheel_inertia;

idx_s2 = unique(round(linspace(1, numel(out_s2.t), 601)));
n_s2 = numel(idx_s2);
scene2 = struct();
scene2.title = 'Scene 2: Full Realistic 1U Mission (Detumble -> Nadir -> Desat -> Eclipse)';
scene2.t_s = out_s2.t(idx_s2);
scene2.r_eci_km = out_s2.r_eci(idx_s2, :) / 1000.0;
scene2.sun_eci = out_s2.sun_eci(idx_s2, :);
scene2.in_eclipse = out_s2.in_eclipse(idx_s2);
scene2.b_eci_uT = out_s2.b_eci(idx_s2, :) * 1e6;
scene2.q = out_s2.q_true(idx_s2, :);
scene2.q_est = out_s2.q_est(idx_s2, :);
scene2.w_deg_s = rad2deg(out_s2.w_true(idx_s2, :));
scene2.w_norm_deg_s = vecnorm(scene2.w_deg_s, 2, 2);
scene2.H_eci = zeros(n_s2, 3);
scene2.m_eci = zeros(n_s2, 3);
scene2.tau_eci = zeros(n_s2, 3);
scene2.om_wheel_rpm = out_s2.om_wheel(idx_s2, :) * (60 / (2 * pi));
scene2.err_est_deg = out_s2.err_est_deg(idx_s2);
scene2.err_true_deg = out_s2.err_true_deg(idx_s2);
scene2.mode = out_s2.mode(idx_s2);
scene2.desat_triggered = out_s2.desat_triggered;

[g_mat, h_mat] = igrf13_coeffs_2025();
for k = 1:n_s2
    ii = idx_s2(k);
    b_eci = out_s2.b_eci(ii, :)';
    R_bi = quaternion_to_dcm_body_from_inertial(out_s2.q_true(ii, :)');
    R_ib = R_bi';
    wb = out_s2.w_true(ii, :)';
    omw = out_s2.om_wheel(ii, :)';
    H_b = J_s2 * wb + J_w_s2 * omw;
    scene2.H_eci(k, :) = (R_ib * H_b)';
    m_b = out_s2.m_act(ii, :)';
    tau_b = out_s2.tau_mag(ii, :)';
    scene2.m_eci(k, :) = (R_ib * m_b)';
    scene2.tau_eci(k, :) = (R_ib * tau_b)';
end

scene3 = struct();
scene3.title = 'Scene 3: Part 3 Sharp 4/3 Phase Transition & Law Comparison';
scene3.sphere_demo = build_part3_sphere_demo();
t_s3 = linspace(0, 5400, 361)';
scene3.t_s = t_s3;
[s3_ag, s3_il, s3_willis, s3_qa] = sim_part3_laws_demo(t_s3, cfg_full, g_mat, h_mat);
scene3.r_eci_km = s3_qa.r_eci_km;
scene3.b_eci_uT = s3_qa.b_eci_uT;
scene3.ag2012 = strip_orbit_fields(s3_ag);
scene3.invernizzi_lovera = strip_orbit_fields(s3_il);
scene3.willis_2024 = strip_orbit_fields(s3_willis);
scene3.question_a = strip_orbit_fields(s3_qa);

p3a = load(fullfile(data_dir, 'part3_question_a.mat'));
scene3.phase_gamma = p3a.res.phase_gamma(1:4:end)';
scene3.phase_planar = p3a.res.phase_planar(1:4:end)';
scene3.phase_constkg = p3a.res.phase_constkg(1:4:end)';
scene3.phase_star = p3a.res.phase_star(1:4:end)';

anim = struct();
anim.meta = struct('earth_radius_km', 6371.0, 'cubesat_size_m', 0.10, 'altitude_km', 500.0);
anim.scene1 = scene1;
anim.scene2 = scene2;
anim.scene3 = scene3;

save(fullfile(data_dir, 'animation_scenes.mat'), 'anim');
json_str = jsonencode(anim);
fid = fopen(fullfile(data_dir, 'animation_scenes.json'), 'w');
fwrite(fid, json_str, 'char');
fclose(fid);

fid_js = fopen(fullfile(web_dir, 'animation_data.js'), 'w');
fwrite(fid_js, ['window.CUBESAT_ANIM_DATA = ' json_str ';' newline], 'char');
fclose(fid_js);

fprintf('Exported Part 4 animation data: JSON %.2f MB, Scene 2 desat_triggered=%d, eclipse_samples=%d/%d\n', ...
    numel(json_str) / 1e6, scene2.desat_triggered, sum(scene2.in_eclipse > 0.5), numel(scene2.in_eclipse));
end

function out = strip_orbit_fields(s)
out = struct();
out.q = s.q;
out.w_deg_s = s.w_deg_s;
out.w_norm_deg_s = s.w_norm_deg_s;
out.H_eci = s.H_eci;
out.m_eci = s.m_eci;
out.tau_eci = s.tau_eci;
end

function out = sim_s1_case(t_out, q0, w0, J_b, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad)
J_inv = inv(J_b);
n_out = numel(t_out);
dt_int = 0.2;
out = struct();
out.r_eci_km = zeros(n_out, 3);
out.b_eci_uT = zeros(n_out, 3);
out.q = zeros(n_out, 4);
out.w_deg_s = zeros(n_out, 3);
out.w_norm_deg_s = zeros(n_out, 1);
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
        [dq1, dw1] = s1_rhs(t_curr, q, w, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        [dq2, dw2] = s1_rhs(t_curr+0.5*h, q+0.5*h*dq1, w+0.5*h*dw1, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        [dq3, dw3] = s1_rhs(t_curr+0.5*h, q+0.5*h*dq2, w+0.5*h*dw2, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        [dq4, dw4] = s1_rhs(t_curr+h, q+h*dq3, w+h*dw3, J_b, J_inv, k_gain, m_lim, use_fixed, r_orb, n_orb, inc_rad);
        q = q + (h/6)*(dq1 + 2*dq2 + 2*dq3 + dq4); q = q / norm(q);
        w = w + (h/6)*(dw1 + 2*dw2 + 2*dw3 + dw4);
        t_curr = t_curr + h;
    end
    u_arg = n_orb * t_target;
    r_eci = r_orb * [cos(u_arg); sin(u_arg) * cos(inc_rad); sin(u_arg) * sin(inc_rad)];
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
    out.r_eci_km(i, :) = (r_eci / 1000.0)';
    out.b_eci_uT(i, :) = (b_eci * 1e6)';
    out.q(i, :) = q';
    out.w_deg_s(i, :) = rad2deg(w)';
    out.w_norm_deg_s(i) = rad2deg(norm(w));
    out.H_eci(i, :) = (R_ib * (J_b * w))';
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

function sd = build_part3_sphere_demo()
T_end = 18.0;
N = 360;
t_grid = linspace(0, T_end, N + 1)';
dt = T_end / N;

x0 = [1; 0; 0];

gamma_sub = 1.95;
w_sub = sqrt(1 - 0.25 * gamma_sub^2);
f_ab = @(L) exp(gamma_sub*L/6)*(cos(w_sub*L) + (gamma_sub/(2*w_sub))*sin(w_sub*L)) - exp(-gamma_sub*L/6)*(cos(w_sub*L) - (gamma_sub/(2*w_sub))*sin(w_sub*L));
L_star = (pi - atan(2*w_sub/gamma_sub)) / w_sub;
L_eq = fzero(f_ab, [L_star, pi / w_sub]);

b_planar = zeros(N + 1, 3);
x_planar = zeros(N + 1, 3);
b_tetra = zeros(N + 1, 3);
x_tetra = zeros(N + 1, 3);
b_poly = zeros(N + 1, 3);
x_poly = zeros(N + 1, 3);
b_locked = zeros(N + 1, 3);
x_locked = zeros(N + 1, 3);

th_tet = acos(1 / 3);
st = sin(th_tet); ct = cos(th_tet);
gamma_tet = sqrt(27 / 8);
gamma_lock = 2.50;

xp = x0; xt = [st; 0; ct]; xq = x0; xl = x0;
E_m = eye(3);
R_turn = [1 0 0; 0 0 -1; 0 1 0];
m_prev = 0;

for k = 0:N
    t = t_grid(k + 1);
    bp = [cos(t); sin(t); 0];
    bt = [st * cos(t / st); st * sin(t / st); ct];
    m_cur = floor(t / L_eq);
    while m_prev < m_cur
        Rz_L = [cos(L_eq), -sin(L_eq), 0; sin(L_eq), cos(L_eq), 0; 0, 0, 1];
        E_m = E_m * Rz_L * R_turn;
        m_prev = m_prev + 1;
    end
    tau_seg = t - m_cur * L_eq;
    bq = E_m * [cos(tau_seg); sin(tau_seg); 0];

    b_planar(k + 1, :) = bp';
    x_planar(k + 1, :) = xp';
    b_tetra(k + 1, :) = bt';
    x_tetra(k + 1, :) = xt';
    b_poly(k + 1, :) = bq';
    x_poly(k + 1, :) = xq';
    b_locked(k + 1, :) = bp';
    x_locked(k + 1, :) = xl';

    if k < N
        n_sub = 8;
        h = dt / n_sub;
        for s = 1:n_sub
            ts = t + (s - 0.5) * h;
            bp_s = [cos(ts); sin(ts); 0];
            bt_s = [st * cos(ts / st); st * sin(ts / st); ct];
            ms = floor(ts / L_eq);
            Em_s = E_m;
            if ms > m_cur
                Rz_L = [cos(L_eq), -sin(L_eq), 0; sin(L_eq), cos(L_eq), 0; 0, 0, 1];
                Em_s = E_m * Rz_L * R_turn;
            end
            bq_s = Em_s * [cos(ts - ms*L_eq); sin(ts - ms*L_eq); 0];

            xp = expm(-gamma_sub * h * (eye(3) - bp_s * bp_s')) * xp;
            xt = expm(-gamma_tet * h * (eye(3) - bt_s * bt_s')) * xt;
            xq = expm(-gamma_sub * h * (eye(3) - bq_s * bq_s')) * xq;
            xl = expm(-gamma_lock * h * (eye(3) - bp_s * bp_s')) * xl;
        end
    end
end

sd = struct();
sd.t = t_grid;
sd.gamma_sub = gamma_sub;
sd.gamma_tet = gamma_tet;
sd.gamma_lock = gamma_lock;
sd.L_eq = L_eq;
sd.cone_half_angle_deg = atand(0.5 * gamma_lock - sqrt(0.25 * gamma_lock^2 - 1));
sd.b_planar = b_planar; sd.x_planar = x_planar; sd.norm_planar = vecnorm(x_planar, 2, 2);
sd.b_tetra = b_tetra;   sd.x_tetra = x_tetra;   sd.norm_tetra = vecnorm(x_tetra, 2, 2);
sd.b_poly = b_poly;     sd.x_poly = x_poly;     sd.norm_poly = vecnorm(x_poly, 2, 2);
sd.b_locked = b_locked; sd.x_locked = x_locked; sd.norm_locked = vecnorm(x_locked, 2, 2);
end

function [o_ag, o_il, o_wi, o_qa] = sim_part3_laws_demo(t_out, cfg, g_mat, h_mat)
mu_e = cfg.mu_earth;
r_orb = cfg.radius_earth_mean + cfg.altitude_m;
n_orb = sqrt(mu_e / (r_orb ^ 3));
T_orb = 2 * pi / n_orb;
inc_rad = deg2rad(51.6);
J_b = cfg.inertia_body;
J_inv = inv(J_b);
q0 = [1; 0; 0; 0];
w0 = [0.5; -0.5; 0.2];

b_sq_vals = zeros(90, 1);
b_unit_orb = zeros(3, 91);
dt_o = T_orb / 90;
for j = 0:90
    tk = j * dt_o;
    [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * tk, mu_e);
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
mu_min_orb = min(eig(M_P_orb));
k_ag = avanzini_giulietti_gain(n_orb, inc_rad, min(eig(J_b)), b_rms_sq);
kappa_spec = sqrt(2.0 / mu_min_orb) * w_rms_field;

o_ag = run_law_trace(t_out, q0, w0, J_b, J_inv, 1, k_ag, kappa_spec, r_orb, n_orb, inc_rad, cfg, g_mat, h_mat);
o_il = run_law_trace(t_out, q0, w0, J_b, J_inv, 2, k_ag, kappa_spec, r_orb, n_orb, inc_rad, cfg, g_mat, h_mat);
o_wi = run_law_trace(t_out, q0, w0, J_b, J_inv, 3, k_ag, kappa_spec, r_orb, n_orb, inc_rad, cfg, g_mat, h_mat);
o_qa = run_law_trace(t_out, q0, w0, J_b, J_inv, 4, k_ag, kappa_spec, r_orb, n_orb, inc_rad, cfg, g_mat, h_mat);
end

function out = run_law_trace(t_out, q0, w0, J_b, J_inv, law_id, k_ag, kappa_spec, r_orb, n_orb, inc_rad, cfg, g_mat, h_mat)
mu_e = cfg.mu_earth;
n_out = numel(t_out);
out = struct();
out.r_eci_km = zeros(n_out, 3);
out.b_eci_uT = zeros(n_out, 3);
out.q = zeros(n_out, 4);
out.w_deg_s = zeros(n_out, 3);
out.w_norm_deg_s = zeros(n_out, 1);
out.H_eci = zeros(n_out, 3);
out.m_eci = zeros(n_out, 3);
out.tau_eci = zeros(n_out, 3);

q = q0 / norm(q0);
w = w0;
t_curr = 0.0;
dt_int = 0.5;
for i = 1:n_out
    t_target = t_out(i);
    while t_curr < t_target - 1e-9
        h = min(dt_int, t_target - t_curr);
        [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * t_curr, mu_e);
        b_eci = igrf13_field_eci(rk, cfg.earth_rot_rate * t_curr, g_mat, h_mat);
        R_bi = quaternion_to_dcm_body_from_inertial(q);
        b_b = R_bi * b_eci;
        m_b = eval_law_m(law_id, b_b, w, J_b, k_ag, kappa_spec, t_curr, r_orb, n_orb, inc_rad, R_bi, cfg, g_mat, h_mat);
        tau_b = cross(m_b, b_b);
        [dq1, dw1] = rb_rhs(q, w, tau_b, J_b, J_inv);
        [dq2, dw2] = rb_rhs(q+0.5*h*dq1, w+0.5*h*dw1, tau_b, J_b, J_inv);
        [dq3, dw3] = rb_rhs(q+0.5*h*dq2, w+0.5*h*dw2, tau_b, J_b, J_inv);
        [dq4, dw4] = rb_rhs(q+h*dq3, w+h*dw3, tau_b, J_b, J_inv);
        q = q + (h/6)*(dq1 + 2*dq2 + 2*dq3 + dq4); q = q / norm(q);
        w = w + (h/6)*(dw1 + 2*dw2 + 2*dw3 + dw4);
        t_curr = t_curr + h;
    end
    [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * t_target, mu_e);
    b_eci = igrf13_field_eci(rk, cfg.earth_rot_rate * t_target, g_mat, h_mat);
    R_bi = quaternion_to_dcm_body_from_inertial(q);
    R_ib = R_bi';
    b_b = R_bi * b_eci;
    m_b = eval_law_m(law_id, b_b, w, J_b, k_ag, kappa_spec, t_target, r_orb, n_orb, inc_rad, R_bi, cfg, g_mat, h_mat);
    tau_b = cross(m_b, b_b);
    out.r_eci_km(i, :) = (rk / 1000.0)';
    out.b_eci_uT(i, :) = (b_eci * 1e6)';
    out.q(i, :) = q';
    out.w_deg_s(i, :) = rad2deg(w)';
    out.w_norm_deg_s(i) = rad2deg(norm(w));
    out.H_eci(i, :) = (R_ib * (J_b * w))';
    out.m_eci(i, :) = (R_ib * m_b)';
    out.tau_eci(i, :) = (R_ib * tau_b)';
end
end

function m_b = eval_law_m(law_id, b_b, w, J_b, k_ag, kappa_spec, t, r_orb, n_orb, inc_rad, R_bi, cfg, g_mat, h_mat)
h_b = J_b * w;
b_sq = max(dot(b_b, b_b), 1e-16);
if law_id == 1
    m_cmd = -k_ag * cross(b_b, w);
elseif law_id == 2
    align = abs(dot(b_b, h_b)) / (sqrt(b_sq) * (norm(h_b) + 1e-8));
    k_proj = (3.5 * kappa_spec) * exp(-4.0 * align);
    m_cmd = -(k_proj / b_sq) * cross(b_b, h_b);
elseif law_id == 3
    dt_p = 600.0;
    [r_f, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * (t + dt_p), cfg.mu_earth);
    b_eci_f = igrf13_field_eci(r_f, cfg.earth_rot_rate * (t + dt_p), g_mat, h_mat);
    b1 = b_b / sqrt(b_sq);
    b2 = (R_bi * b_eci_f) / norm(b_eci_f);
    S1 = [0 -b1(3) b1(2); b1(3) 0 -b1(1); -b1(2) b1(1) 0];
    S2 = [0 -b2(3) b2(2); b2(3) 0 -b2(1); -b2(2) b2(1) 0];
    b_bar = [S1; S2];
    Z = [eye(3), zeros(3, 3); zeros(3, 3), zeros(3, 3)];
    Q1 = Z * (b_bar * b_bar') * Z;
    Q2 = 100.0 * (b_bar * b_bar');
    q1 = -Z * (b_bar * h_b);
    q2 = -100.0 * (b_bar * h_b);
    mu_bar = (eye(6) + Q1 + Q2) \ (q1 + q2);
    m_cmd = 0.2 * tanh(3.5e3 * mu_bar(1:3));
else
    m_cmd = -(kappa_spec / b_sq) * cross(b_b, h_b);
end
m_b = max(min(m_cmd, 0.2), -0.2);
end

function [dq, dw] = rb_rhs(q, w, tau_b, J_b, J_inv)
q = q / norm(q);
dq = quaternion_kinematics(q, w);
dw = J_inv * (tau_b - cross(w, J_b * w));
end
