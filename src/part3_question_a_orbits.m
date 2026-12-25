function res = part3_question_a_orbits()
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
T_orb = 2 * pi / n_orb;
w_e = 7.2921159e-5;
[g_mat, h_mat] = igrf13_coeffs_2025();

inc_list_deg = [10, 20, 30, 40, 51.6, 60, 70, 80, 90, 97.4];
n_inc = numel(inc_list_deg);

res = struct();
res.inc_deg = inc_list_deg;
res.mean_motion = n_orb;
res.orbit_period_s = T_orb;
res.w_rms = zeros(n_inc, 1);
res.w_mean = zeros(n_inc, 1);
res.mu_min_mp = zeros(n_inc, 1);
res.b_rms = zeros(n_inc, 1);
res.kappa_ag = zeros(n_inc, 1);
res.lam_ag = zeros(n_inc, 1);
res.kappa_floq_opt = zeros(n_inc, 1);
res.lam_floq_opt = zeros(n_inc, 1);
res.kappa_spec_rule = zeros(n_inc, 1);
res.lam_spec_rule = zeros(n_inc, 1);
res.lam_speed_matched = zeros(n_inc, 1);
res.c_speed_opt = zeros(n_inc, 1);
res.lam_pulsed_4x = zeros(n_inc, 1);
res.lam_err_step_ref = zeros(n_inc, 1);

N_steps = 1440;
dt = T_orb / N_steps;

for ii = 1:n_inc
    inc_rad = deg2rad(inc_list_deg(ii));
    b_unit = zeros(3, N_steps + 1);
    b_mag = zeros(1, N_steps + 1);
    for k = 0:N_steps
        tk = k * dt;
        [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * tk, mu_e);
        bv = igrf13_field_eci(rk, w_e * tk, g_mat, h_mat);
        b_mag(k + 1) = norm(bv);
        b_unit(:, k + 1) = bv / b_mag(k + 1);
    end
    b_mid = zeros(3, N_steps);
    bdot_norm = zeros(1, N_steps);
    M_P = zeros(3, 3);
    for k = 1:N_steps
        bm = 0.5 * (b_unit(:, k) + b_unit(:, k + 1));
        bm = bm / norm(bm);
        b_mid(:, k) = bm;
        bd = (b_unit(:, k + 1) - b_unit(:, k)) / dt;
        bdot_norm(k) = norm(bd);
        M_P = M_P + (eye(3) - bm * bm') / N_steps;
    end

    w_rms = sqrt(mean(bdot_norm .^ 2));
    w_mean = mean(bdot_norm);
    mu_min = min(eig(M_P));
    res.w_rms(ii) = w_rms;
    res.w_mean(ii) = w_mean;
    res.mu_min_mp(ii) = mu_min;
    res.b_rms(ii) = sqrt(mean(b_mag .^ 2));

    k_ag = 2 * n_orb * (1 + sin(inc_rad));
    res.kappa_ag(ii) = k_ag;
    res.lam_ag(ii) = orbit_floquet_rate(b_mid, dt, k_ag * ones(1, N_steps));

    k_grid = logspace(log10(0.3 * n_orb), log10(15 * n_orb), 160);
    lam_grid = zeros(size(k_grid));
    for ig = 1:numel(k_grid)
        lam_grid(ig) = orbit_floquet_rate(b_mid, dt, k_grid(ig) * ones(1, N_steps));
    end
    [~, imax] = max(lam_grid);
    lo = k_grid(max(1, imax - 2));
    hi = k_grid(min(numel(k_grid), imax + 2));
    [k_opt, f_opt] = fminbnd(@(kk) -orbit_floquet_rate(b_mid, dt, kk * ones(1, N_steps)), lo, hi, optimset('TolX', 1e-9));
    if -f_opt < lam_grid(imax)
        k_opt = k_grid(imax);
        f_opt = -lam_grid(imax);
    end
    res.kappa_floq_opt(ii) = k_opt;
    res.lam_floq_opt(ii) = -f_opt;

    k_spec = sqrt(2.0 / mu_min) * w_rms;
    res.kappa_spec_rule(ii) = k_spec;
    res.lam_spec_rule(ii) = orbit_floquet_rate(b_mid, dt, k_spec * ones(1, N_steps));

    [c_opt, f_sm] = fminbnd(@(cc) -orbit_floquet_rate(b_mid, dt, cc * bdot_norm), 0.5, 3.0, optimset('TolX', 1e-6));
    res.c_speed_opt(ii) = c_opt;
    res.lam_speed_matched(ii) = -f_sm;

    k_hi = 4.0 * k_opt;
    best_p = 0;
    for n_cyc = [4, 6, 8]
        for duty = [0.25, 0.35, 0.50]
            k_vec = zeros(1, N_steps);
            for k = 1:N_steps
                ph = mod((k - 1) * n_cyc / N_steps, 1.0);
                if ph < duty
                    k_vec(k) = k_hi;
                end
            end
            best_p = max(best_p, orbit_floquet_rate(b_mid, dt, k_vec));
        end
    end
    res.lam_pulsed_4x(ii) = best_p;

    N_fine = 2880;
    dt_f = T_orb / N_fine;
    b_mid_f = zeros(3, N_fine);
    for k = 1:N_fine
        tk = (k - 0.5) * dt_f;
        [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * tk, mu_e);
        bv = igrf13_field_eci(rk, w_e * tk, g_mat, h_mat);
        b_mid_f(:, k) = bv / norm(bv);
    end
    lam_fine = orbit_floquet_rate(b_mid_f, dt_f, k_opt * ones(1, N_fine));
    res.lam_err_step_ref(ii) = abs(lam_fine - res.lam_floq_opt(ii));
end

g_curve = linspace(0.05, 3.0, 296);
lam_planar_curve = zeros(size(g_curve));
lam_star_curve = zeros(size(g_curve));
lam_constkg_curve = zeros(size(g_curve));
for j = 1:numel(g_curve)
    gg = g_curve(j);
    if gg < 2.0
        lam_planar_curve(j) = 0.5 * gg;
        lam_star_curve(j) = (2 / 3) * gg;
    else
        lam_planar_curve(j) = 0.5 * gg - sqrt(0.25 * gg * gg - 1);
        lam_star_curve(j) = lam_planar_curve(j);
    end
    if gg <= sqrt(27 / 8)
        lam_constkg_curve(j) = (2 / 3) * gg;
    else
        kgs = linspace(0, 1.0, 401);
        best_c = 0;
        for kk = kgs
            rr = roots([1, 2 * gg, gg^2 + kk^2 + 1, gg]);
            best_c = max(best_c, -max(real(rr)));
        end
        lam_constkg_curve(j) = best_c;
    end
end
res.phase_gamma = g_curve;
res.phase_planar = lam_planar_curve;
res.phase_constkg = lam_constkg_curve;
res.phase_star = lam_star_curve;

inc_516 = deg2rad(51.6);
k_sweep = logspace(log10(0.2 * n_orb), log10(300 * n_orb), 80);
b_mid_516 = zeros(3, N_steps);
bdot_516 = zeros(1, N_steps);
for k = 1:N_steps
    tk0 = (k - 1) * dt;
    tk1 = k * dt;
    [r0, ~] = kepler_to_eci(r_orb, 0, inc_516, 0, 0, n_orb * tk0, mu_e);
    [r1, ~] = kepler_to_eci(r_orb, 0, inc_516, 0, 0, n_orb * tk1, mu_e);
    b0 = igrf13_field_eci(r0, w_e * tk0, g_mat, h_mat); b0 = b0 / norm(b0);
    b1 = igrf13_field_eci(r1, w_e * tk1, g_mat, h_mat); b1 = b1 / norm(b1);
    bm = 0.5 * (b0 + b1); b_mid_516(:, k) = bm / norm(bm);
    bdot_516(k) = norm(b1 - b0) / dt;
end
lam_sweep_516 = zeros(size(k_sweep));
for j = 1:numel(k_sweep)
    lam_sweep_516(j) = orbit_floquet_rate(b_mid_516, dt, k_sweep(j) * ones(1, N_steps));
end
res.sweep_516_kappa = k_sweep;
res.sweep_516_lam = lam_sweep_516;
res.sweep_516_small_asymp = k_sweep * res.mu_min_mp(5);
res.sweep_516_large_asymp = (res.w_rms(5) ^ 2) ./ k_sweep;

cfg_base = cubesat_default_config();
J_asym = cfg_base.inertia_body;
[res.ext_mi_time_min, res.ext_mj_time_min] = compare_inertia_scaling(J_asym, n_orb, inc_516, r_orb, w_e, g_mat, h_mat, res.kappa_floq_opt(5));
[res.ext_zoh_dts, res.ext_zoh_wmax_deg_s] = check_zoh_sampling_limit(J_asym);
res.ext_noise_floor_deg_s = rad2deg(cfg_base.mag_noise_std_t / res.b_rms(5) * res.w_rms(5) * 10);

save(fullfile(data_dir, 'part3_question_a.mat'), 'res');

fprintf('=== PART 3 QUESTION A: IGRF-13 LEO ORBIT FLOQUET OPTIMAL GAIN TABLE ===\n');
fprintf('  %5s | %7s | %7s | %8s | %8s | %8s | %8s | %8s | %8s | %8s\n', ...
    'Inc', 'W_rms/n', 'mu_min', 'k_AG/n', 'k_Floq/n', 'lam_AG/n', 'lam_Fl/n', 'lam_Sp/n', 'lam_TV/n', 'step_err');
for ii = 1:n_inc
    fprintf('  %5.1f | %7.3f | %7.4f | %8.3f | %8.3f | %8.4f | %8.4f | %8.4f | %8.4f | %8.1e\n', ...
        res.inc_deg(ii), res.w_rms(ii)/n_orb, res.mu_min_mp(ii), ...
        res.kappa_ag(ii)/n_orb, res.kappa_floq_opt(ii)/n_orb, ...
        res.lam_ag(ii)/n_orb, res.lam_floq_opt(ii)/n_orb, res.lam_spec_rule(ii)/n_orb, ...
        res.lam_speed_matched(ii)/n_orb, res.lam_err_step_ref(ii)/n_orb);
end
fprintf('Unequal J extension (51.6 deg, worst of 8 starts): M=I %.1f min vs M=J %.1f min\n', ...
    res.ext_mi_time_min, res.ext_mj_time_min);
end

function lam = orbit_floquet_rate(b_mid, dt, kappa_vec)
N = size(b_mid, 2);
M = eye(3);
for k = 1:N
    bk = b_mid(:, k);
    P = eye(3) - bk * bk';
    M = expm(-kappa_vec(k) * dt * P) * M;
end
lam = -log(max(abs(eig(M)))) / (N * dt);
end

function [t_mi_min, t_mj_min] = compare_inertia_scaling(J_b, n_orb, inc_rad, r_orb, w_e, g_mat, h_mat, k_opt)
J_inv = inv(J_b);
mu_e = 3.986004418e14;
dt = 0.2;
T = 7200;
N = round(T / dt);
q_starts = [1 0 0 0; 0 1 0 0; 0 0 1 0; 0 0 0 1; 0.5 0.5 0.5 0.5; 0.7071 0.7071 0 0; 0.7071 0 0.7071 0; 0.5 -0.5 0.5 -0.5];
w0 = [0.5; -0.5; 0.2];
t_mi = 0; t_mj = 0;
j_min = min(eig(J_b));
for s = 1:8
    for mode = 1:2
        q = q_starts(s, :)' / norm(q_starts(s, :));
        w = w0;
        t_hit = T;
        for k = 1:N
            tk = (k - 1) * dt;
            [rk, ~] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * tk, mu_e);
            b_eci = igrf13_field_eci(rk, w_e * tk, g_mat, h_mat);
            [dq1, dw1] = rhs_iner(q, w, b_eci, J_b, J_inv, k_opt, j_min, mode);
            [dq2, dw2] = rhs_iner(q+0.5*dt*dq1, w+0.5*dt*dw1, b_eci, J_b, J_inv, k_opt, j_min, mode);
            [dq3, dw3] = rhs_iner(q+0.5*dt*dq2, w+0.5*dt*dw2, b_eci, J_b, J_inv, k_opt, j_min, mode);
            [dq4, dw4] = rhs_iner(q+dt*dq3, w+dt*dw3, b_eci, J_b, J_inv, k_opt, j_min, mode);
            q = q + (dt/6)*(dq1 + 2*dq2 + 2*dq3 + dq4); q = q / norm(q);
            w = w + (dt/6)*(dw1 + 2*dw2 + 2*dw3 + dw4);
            if rad2deg(norm(w)) < 1.0 && t_hit == T
                t_hit = tk;
                break;
            end
        end
        if mode == 1
            t_mi = max(t_mi, t_hit / 60);
        else
            t_mj = max(t_mj, t_hit / 60);
        end
    end
end
t_mi_min = t_mi;
t_mj_min = t_mj;
end

function [dq, dw] = rhs_iner(q, w, b_eci, J_b, J_inv, k_opt, j_min, mode)
q = q / norm(q);
b_body = quaternion_to_dcm_body_from_inertial(q) * b_eci;
b_sq = dot(b_body, b_body);
if mode == 1
    m = -(k_opt * j_min / b_sq) * cross(b_body, w);
else
    m = -(k_opt / b_sq) * cross(b_body, J_b * w);
end
m = max(min(m, 0.2), -0.2);
tau = cross(m, b_body);
dq = quaternion_kinematics(q, w);
dw = J_inv * (tau - cross(w, J_b * w));
end

function [dts, wmax_deg_s] = check_zoh_sampling_limit(J_b)
dts = [0.1, 0.2, 0.5, 1.0, 2.0];
wmax_deg_s = zeros(size(dts));
for i = 1:numel(dts)
    delay_s = 0.5 * dts(i);
    wmax_deg_s(i) = rad2deg(pi / (2 * delay_s));
end
end
