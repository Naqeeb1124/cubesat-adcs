function res = part3_magnetic_only_pointing()
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
run('C:\Users\PC\tools\setup_tools.m');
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
inc_rad = deg2rad(70.0);
[g_mat, h_mat] = igrf13_coeffs_2025();

Jx = 0.0021;
Jy = 0.0024;
Jz = 0.0019;
J_b = diag([Jx, Jy, Jz]);
J_inv = inv(J_b);

kx = (Jy - Jz) / Jx;
ky = (Jx - Jz) / Jy;
kz = (Jy - Jx) / Jz;

A_c = [
    0, 0, 0, 1, 0, 0;
    0, 0, 0, 0, 1, 0;
    0, 0, 0, 0, 0, 1;
    -4 * n_orb^2 * kx, 0, 0, 0, 0, n_orb * (1 - kx);
    0, -3 * n_orb^2 * ky, 0, 0, 0, 0;
    0, 0, -n_orb^2 * kz, -n_orb * (1 - kz), 0, 0
];

N_grid = 300;
dt = T_orb / N_grid;
B_lvlh_seq = zeros(3, N_grid);
A_d = expm(A_c * dt);
B_d_seq = zeros(6, 3, N_grid);

for k = 1:N_grid
    tk = (k - 1) * dt;
    [rk, vk] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * tk, mu_e);
    b_eci = igrf13_field_eci(rk, w_e * tk, g_mat, h_mat);
    [q_lvlh, ~] = lvlh_target_frame(rk, vk);
    R_lvlh_from_eci = quaternion_to_dcm_body_from_inertial(q_lvlh);
    b_l = R_lvlh_from_eci * b_eci;
    B_lvlh_seq(:, k) = b_l;
    B_skew = [0, -b_l(3), b_l(2); b_l(3), 0, -b_l(1); -b_l(2), b_l(1), 0];
    B_c = [zeros(3, 3); -J_inv * B_skew];
    B_d_seq(:, :, k) = (A_c \ (A_d - eye(6))) * B_c;
end

Q_lqr = diag([1.0, 1.0, 1.0, 4e5, 4e5, 4e5]);
R_lqr = diag([4e4, 4e4, 4e4]);
P_seq = zeros(6, 6, N_grid + 1);
P_seq(:, :, N_grid + 1) = Q_lqr;
K_seq = zeros(3, 6, N_grid);

for sweep = 1:40
    P_prev_start = P_seq(:, :, 1);
    for k = N_grid:-1:1
        Bk = B_d_seq(:, :, k);
        Pn = P_seq(:, :, k + 1);
        S_k = R_lqr + Bk' * Pn * Bk;
        Kk = S_k \ (Bk' * Pn * A_d);
        K_seq(:, :, k) = Kk;
        Acl = A_d - Bk * Kk;
        Pk = Q_lqr + Kk' * R_lqr * Kk + Acl' * Pn * Acl;
        P_seq(:, :, k) = 0.5 * (Pk + Pk');
    end
    P_seq(:, :, N_grid + 1) = P_seq(:, :, 1);
    dP = norm(P_seq(:, :, 1) - P_prev_start, 'fro') / max(1e-12, norm(P_seq(:, :, 1), 'fro'));
    if dP < 1e-12
        break;
    end
end

Phi_mono = eye(6);
for k = 1:N_grid
    Phi_mono = (A_d - B_d_seq(:, :, k) * K_seq(:, :, k)) * Phi_mono;
end
floquet_mults = eig(Phi_mono);
floquet_mags = sort(abs(floquet_mults), 'descend');
floquet_exps = log(floquet_mags) / T_orb;

N_fine = 600;
dt_f = T_orb / N_fine;
A_df = expm(A_c * dt_f);
Phi_mono_fine = eye(6);
for k = 1:N_fine
    tk = (k - 1) * dt_f;
    [rk, vk] = kepler_to_eci(r_orb, 0, inc_rad, 0, 0, n_orb * tk, mu_e);
    b_eci = igrf13_field_eci(rk, w_e * tk, g_mat, h_mat);
    [q_lvlh, ~] = lvlh_target_frame(rk, vk);
    b_l = quaternion_to_dcm_body_from_inertial(q_lvlh) * b_eci;
    B_skew = [0, -b_l(3), b_l(2); b_l(3), 0, -b_l(1); -b_l(2), b_l(1), 0];
    B_cf = [zeros(3, 3); -J_inv * B_skew];
    B_df = (A_c \ (A_df - eye(6))) * B_cf;
    idx_k = min(N_grid, floor((k - 1) / 2) + 1);
    Phi_mono_fine = (A_df - B_df * K_seq(:, :, idx_k)) * Phi_mono_fine;
end
floquet_mags_fine = sort(abs(eig(Phi_mono_fine)), 'descend');

n_orbits_sim = 5;
n_sim = n_orbits_sim * N_grid;
axis0 = [0.60; -0.50; 0.6245];
axis0 = axis0 / norm(axis0);
ang0 = deg2rad(55.0);
q0 = [cos(0.5 * ang0); sin(0.5 * ang0) * axis0];
w_rel0 = [deg2rad(0.25); deg2rad(-0.20); deg2rad(0.15)];

q_plqr = zeros(4, n_sim + 1);
w_plqr = zeros(3, n_sim + 1);
m_plqr = zeros(3, n_sim);
err_plqr = zeros(n_sim + 1, 1);
q_plqr(:, 1) = q0;
w_plqr(:, 1) = w_rel0;
err_plqr(1) = rad2deg(2 * acos(min(1.0, abs(q0(1)))));

for k = 1:n_sim
    idx_p = mod(k - 1, N_grid) + 1;
    xk = state_from_quat_rate(q_plqr(:, k), w_plqr(:, k));
    mk = -K_seq(:, :, idx_p) * xk;
    mk = max(min(mk, 0.2), -0.2);
    m_plqr(:, k) = mk;
    [q_plqr(:, k + 1), w_plqr(:, k + 1)] = step_nonlinear_quat_lvlh(q_plqr(:, k), w_plqr(:, k), mk, B_lvlh_seq(:, idx_p), J_b, J_inv, n_orb, dt);
    err_plqr(k + 1) = rad2deg(2 * acos(min(1.0, abs(q_plqr(1, k + 1)))));
end

import casadi.*
H_mpc = 20;
cost_scale = 1e-4;
opti = Opti('conic');
X_v = opti.variable(6, H_mpc + 1);
U_v = opti.variable(3, H_mpc);
p_x0 = opti.parameter(6, 1);
p_B = cell(H_mpc, 1);
for j = 1:H_mpc
    p_B{j} = opti.parameter(6, 3);
end
p_Pterm = opti.parameter(6, 6);

opti.subject_to(X_v(:, 1) == p_x0);
cost = 0;
for j = 1:H_mpc
    opti.subject_to(X_v(:, j + 1) == A_d * X_v(:, j) + p_B{j} * U_v(:, j));
    opti.subject_to(-0.2 <= U_v(:, j) <= 0.2);
    cost = cost + cost_scale * (X_v(:, j)' * Q_lqr * X_v(:, j) + U_v(:, j)' * R_lqr * U_v(:, j));
end
cost = cost + cost_scale * (X_v(:, H_mpc + 1)' * p_Pterm * X_v(:, H_mpc + 1));
opti.minimize(cost);

use_qp_solver = false;
try
    opti.solver('qpoases', struct('print_time', false, 'printLevel', 'none'));
    use_qp_solver = true;
catch
    opti = Opti();
    X_v = opti.variable(6, H_mpc + 1);
    U_v = opti.variable(3, H_mpc);
    p_x0 = opti.parameter(6, 1);
    p_B = cell(H_mpc, 1);
    for j = 1:H_mpc
        p_B{j} = opti.parameter(6, 3);
    end
    p_Pterm = opti.parameter(6, 6);
    opti.subject_to(X_v(:, 1) == p_x0);
    cost = 0;
    for j = 1:H_mpc
        opti.subject_to(X_v(:, j + 1) == A_d * X_v(:, j) + p_B{j} * U_v(:, j));
        opti.subject_to(-0.2 <= U_v(:, j) <= 0.2);
        cost = cost + cost_scale * (X_v(:, j)' * Q_lqr * X_v(:, j) + U_v(:, j)' * R_lqr * U_v(:, j));
    end
    cost = cost + cost_scale * (X_v(:, H_mpc + 1)' * p_Pterm * X_v(:, H_mpc + 1));
    opti.minimize(cost);
    opti.solver('ipopt', struct('print_time', false), struct('print_level', 0, 'sb', 'yes', 'max_iter', 250, 'tol', 1e-6, 'acceptable_tol', 1e-4));
end

q_mpc = zeros(4, n_sim + 1);
w_mpc = zeros(3, n_sim + 1);
m_mpc = zeros(3, n_sim);
err_mpc = zeros(n_sim + 1, 1);
q_mpc(:, 1) = q0;
w_mpc(:, 1) = w_rel0;
err_mpc(1) = err_plqr(1);

for k = 1:n_sim
    xk = state_from_quat_rate(q_mpc(:, k), w_mpc(:, k));
    opti.set_value(p_x0, xk);
    for j = 1:H_mpc
        idx_j = mod(k + j - 2, N_grid) + 1;
        opti.set_value(p_B{j}, B_d_seq(:, :, idx_j));
    end
    idx_term = mod(k + H_mpc - 1, N_grid) + 1;
    opti.set_value(p_Pterm, P_seq(:, :, idx_term));

    if ~use_qp_solver
        X_guess = zeros(6, H_mpc + 1);
        U_guess = zeros(3, H_mpc);
        X_guess(:, 1) = xk;
        for j = 1:H_mpc
            idx_j = mod(k + j - 2, N_grid) + 1;
            uj = max(min(-K_seq(:, :, idx_j) * X_guess(:, j), 0.2), -0.2);
            U_guess(:, j) = uj;
            X_guess(:, j + 1) = A_d * X_guess(:, j) + B_d_seq(:, :, idx_j) * uj;
        end
        opti.set_initial(X_v, X_guess);
        opti.set_initial(U_v, U_guess);
    end

    sol = opti.solve();
    mk = sol.value(U_v(:, 1));
    m_mpc(:, k) = mk;
    idx_p = mod(k - 1, N_grid) + 1;
    [q_mpc(:, k + 1), w_mpc(:, k + 1)] = step_nonlinear_quat_lvlh(q_mpc(:, k), w_mpc(:, k), mk, B_lvlh_seq(:, idx_p), J_b, J_inv, n_orb, dt);
    err_mpc(k + 1) = rad2deg(2 * acos(min(1.0, abs(q_mpc(1, k + 1)))));
end

res = struct();
res.t_s = (0:n_sim)' * dt;
res.orbit_period_s = T_orb;
res.n_orbits_sim = n_orbits_sim;
res.dpre_sweeps = sweep;
res.dpre_rel_diff = dP;
res.floquet_mults = floquet_mults;
res.floquet_mags = floquet_mags;
res.floquet_mags_fine = floquet_mags_fine;
res.floquet_exps = floquet_exps;
res.max_floquet_mag = max(floquet_mags);
res.floquet_step_err = max(abs(floquet_mags - floquet_mags_fine));
res.floquet_stable = max(floquet_mags) < 1.0;
res.q_plqr = q_plqr;
res.w_plqr = w_plqr;
res.m_plqr = m_plqr;
res.q_mpc = q_mpc;
res.w_mpc = w_mpc;
res.m_mpc = m_mpc;
res.plqr_err_deg = err_plqr;
res.mpc_err_deg = err_mpc;
res.plqr_final_err_deg = err_plqr(end);
res.mpc_final_err_deg = err_mpc(end);
res.plqr_sat_frac = mean(max(abs(m_plqr), [], 1) >= 0.199);
res.mpc_sat_frac = mean(max(abs(m_mpc), [], 1) >= 0.199);
res.plqr_energy = sum(vecnorm(m_plqr, 2, 1) .^ 2) * dt;
res.mpc_energy = sum(vecnorm(m_mpc, 2, 1) .^ 2) * dt;

save(fullfile(data_dir, 'part3_magnetic_pointing.mat'), 'res');

fprintf('=== PART 3 BASELINE #3: MAGNETIC-ONLY POINTING (WHEEL FAILURE) ===\n');
fprintf('  DPRE converged in %d sweeps (rel diff = %.2e)\n', sweep, dP);
fprintf('  Floquet multipliers (N=%d): [%s]\n', N_grid, num2str(floquet_mags', '%.5f '));
fprintf('  Floquet multipliers (N=%d): [%s] (max diff = %.2e)\n', N_fine, num2str(floquet_mags_fine', '%.5f '), res.floquet_step_err);
fprintf('  Max |mu| = %.5f (< 1 => STABLE=%d)\n', res.max_floquet_mag, res.floquet_stable);
fprintf('  %d-orbit nonlinear quaternion test (init=%.1f deg):\n', n_orbits_sim, err_plqr(1));
fprintf('    PLQR: end=%.4f deg, E=%.3f A^2 m^4 s, sat=%.1f%%\n', res.plqr_final_err_deg, res.plqr_energy, 100 * res.plqr_sat_frac);
fprintf('    MPC : end=%.4f deg, E=%.3f A^2 m^4 s, sat=%.1f%%\n', res.mpc_final_err_deg, res.mpc_energy, 100 * res.mpc_sat_frac);
end

function x = state_from_quat_rate(q, w_rel)
if q(1) < 0
    q = -q;
end
ang = 2 * acos(min(1.0, q(1)));
s = norm(q(2:4));
if s > 1e-12
    rotvec = (ang / s) * q(2:4);
else
    rotvec = 2 * q(2:4);
end
x = [rotvec; w_rel];
end

function [q_next, w_next] = step_nonlinear_quat_lvlh(q, w_rel, m_cmd, b_lvlh, J_b, J_inv, n_orb, dt)
n_sub = 10;
h = dt / n_sub;
qc = q;
wc = w_rel;
for s = 1:n_sub
    [dq1, dw1] = nl_quat_lvlh_rhs(qc, wc, m_cmd, b_lvlh, J_b, J_inv, n_orb);
    [dq2, dw2] = nl_quat_lvlh_rhs(qc + 0.5*h*dq1, wc + 0.5*h*dw1, m_cmd, b_lvlh, J_b, J_inv, n_orb);
    [dq3, dw3] = nl_quat_lvlh_rhs(qc + 0.5*h*dq2, wc + 0.5*h*dw2, m_cmd, b_lvlh, J_b, J_inv, n_orb);
    [dq4, dw4] = nl_quat_lvlh_rhs(qc + h*dq3, wc + h*dw3, m_cmd, b_lvlh, J_b, J_inv, n_orb);
    qc = qc + (h / 6) * (dq1 + 2*dq2 + 2*dq3 + dq4);
    qc = qc / norm(qc);
    wc = wc + (h / 6) * (dw1 + 2*dw2 + 2*dw3 + dw4);
end
q_next = qc;
w_next = wc;
end

function [dq, dw_rel] = nl_quat_lvlh_rhs(q, w_rel, m_cmd, b_lvlh, J_b, J_inv, n_orb)
q = q / norm(q);
R_b_from_l = quaternion_to_dcm_body_from_inertial(q);
w_lvlh_b = R_b_from_l * [0; -n_orb; 0];
w_b = w_rel + w_lvlh_b;
nadir_b = R_b_from_l * [0; 0; 1];
tau_gg = 3 * n_orb^2 * cross(nadir_b, J_b * nadir_b);
b_b = R_b_from_l * b_lvlh;
tau_mag = cross(m_cmd, b_b);
w_b_dot = J_inv * (tau_mag + tau_gg - cross(w_b, J_b * w_b));
w_lvlh_dot = -cross(w_rel, w_lvlh_b);
dq = quaternion_kinematics(q, w_rel);
dw_rel = w_b_dot - w_lvlh_dot;
end
