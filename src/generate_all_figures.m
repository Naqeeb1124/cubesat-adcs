function generate_all_figures()
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
data_dir = fullfile(repo_root, 'data');
fig_dir = fullfile(repo_root, 'docs', 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

set(0, 'DefaultFigureVisible', 'off');
set(0, 'DefaultAxesFontName', 'Helvetica');
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultLineLineWidth', 1.7);

c_blue = [0.07, 0.35, 0.65];
c_red = [0.80, 0.18, 0.16];
c_green = [0.10, 0.56, 0.32];
c_amber = [0.85, 0.52, 0.05];
c_purple = [0.48, 0.22, 0.62];
c_gray = [0.42, 0.45, 0.50];

p1 = load(fullfile(data_dir, 'part1_results.mat'));
r1 = p1.results;

f = figure('Position', [100, 100, 1080, 420], 'Color', 'w');
subplot(1, 2, 1);
plot(r1.t_fixed_s / 60, rad2deg(r1.w_fixed_norm_rad_s), '-', 'Color', c_red, 'LineWidth', 2.0);
hold on;
yline(rad2deg(r1.fixed_expected_rad_s), '--', 'Color', c_red, 'LineWidth', 1.2);
plot(r1.t_stall_s / 60, r1.w_stall_deg_s, '-', 'Color', c_amber, 'LineWidth', 2.0);
plot(r1.t_det_s / 60, r1.w_det_deg_s, '-', 'Color', c_blue, 'LineWidth', 2.2);
yline(1.0, ':', 'Color', c_gray, 'LineWidth', 1.2);
grid on; box on;
xlim([0, 90]); ylim([0, 46]);
xlabel('Time (min)');
ylabel('Body angular rate norm (deg/s)');
title('A. Original Bugs vs Tuned Tilted-Dipole Detumbling (51.6 deg)');
legend({'Original fixed B, k=4e5 (1000 s)', 'Exact |w(0) . b| = 23.06 deg/s', 'Tilted dipole, k=4e5 (gain freezing)', 'Tilted dipole, AG2012 k=6638', '1 deg/s target'}, 'Location', 'northeast', 'FontSize', 8);

subplot(1, 2, 2);
labels = {'51.6/4e5', '51.6/1e4', '51.6/6e3', '97.4/4e5', '97.4/1e4', '97.4/4e3', '30.0/6e3'};
bh = bar(r1.table_rate_90_deg_s, 'FaceColor', 'flat');
for bi = 1:numel(r1.table_rate_90_deg_s)
    if r1.table_specs(bi, 2) > 1e5
        bh.CData(bi, :) = c_red;
    elseif r1.table_specs(bi, 1) < 35
        bh.CData(bi, :) = c_amber;
    else
        bh.CData(bi, :) = c_blue;
    end
end
set(gca, 'XTick', 1:7, 'XTickLabel', labels, 'XTickLabelRotation', 25);
grid on; box on;
ylabel('Worst-of-8 rate after 90 min (deg/s)');
title('B. Tilted-Dipole 7-Case Verification (500 km, J=0.002 I)');
for bi = 1:7
    text(bi, r1.table_rate_90_deg_s(bi) + 1.0, sprintf('%.2f', r1.table_rate_90_deg_s(bi)), 'HorizontalAlignment', 'center', 'FontSize', 8.5);
end
ylim([0, max(r1.table_rate_90_deg_s) * 1.18]);
save_fig(f, fig_dir, 'fig01_part1_detumble_bugs');

f = figure('Position', [100, 100, 1080, 400], 'Color', 'w');
subplot(1, 2, 1);
semilogy(r1.t_nadir_abs_s / 60, max(r1.err_nadir_abs_deg, 1e-4), '-', 'Color', c_red, 'LineWidth', 1.9);
hold on;
yline(r1.nadir_abs_analytic_deg, '--', 'Color', c_red, 'LineWidth', 1.2);
semilogy(r1.t_nadir_rel_s / 60, max(r1.err_nadir_rel_deg, 1e-4), '-', 'Color', c_blue, 'LineWidth', 2.0);
yline(0.01, ':', 'Color', c_green, 'LineWidth', 1.3);
grid on; box on;
xlim([0, 65]); ylim([1e-4, 60]);
xlabel('Time (min)');
ylabel('Nadir pointing error (deg, log scale)');
title('A. Nadir Error: Absolute vs Relative-Rate Damping');
legend({'Absolute damping (2.017 deg steady)', 'Analytic 2 asin(Kd n / Kp) = 2.017 deg', 'Fixed relative damping (0.0032 deg)', '0.01 deg gate'}, 'Location', 'northeast', 'FontSize', 8);

subplot(1, 2, 2);
plot(r1.t_nadir_rel_s / 60, r1.om_nadir_rel_norm, '-', 'Color', c_green, 'LineWidth', 2.0);
grid on; box on;
xlim([0, 66.7]);
xlabel('Time (min)');
ylabel('Reaction wheel speed norm (rad/s)');
title('B. Corrected Magnetic Momentum Dumping (Wheel Only)');
text(12, 20, sprintf('Start: %.2f rad/s\nEnd:   %.2f rad/s', r1.nadir_wheel_start_norm, r1.nadir_wheel_end_norm), 'BackgroundColor', 'w', 'EdgeColor', c_gray, 'FontSize', 9);
save_fig(f, fig_dir, 'fig02_part1_nadir_fix');

p2 = load(fullfile(data_dir, 'part2_results.mat'));
r2 = p2.results;
nom = p2.out_nom;
des = p2.out_desat_demo;

f = figure('Position', [100, 100, 1120, 740], 'Color', 'w');
t_min = nom.t / 60;
ec_idx = find(nom.in_eclipse > 0.5);

subplot(3, 1, 1);
yyaxis left
plot(t_min, rad2deg(vecnorm(nom.w_true, 2, 2)), '-', 'Color', c_blue, 'LineWidth', 1.8);
ylabel('Body rate norm (deg/s)');
ylim([0, max(rad2deg(vecnorm(nom.w_true, 2, 2))) * 1.1]);
yyaxis right
plot(t_min, nom.err_est_deg, '-', 'Color', c_green, 'LineWidth', 1.5);
hold on;
plot(t_min, nom.err_true_deg, '--', 'Color', c_amber, 'LineWidth', 1.2);
ylabel('Nadir error (deg)');
ylim([0, 25]);
grid on; box on;
xlim([0, t_min(end)]);
title('A. Realistic 1U Mission: Detumbling to Nadir Pointing with Eclipse Shading');
legend({'Body rate |w|', 'Estimated nadir error', 'True nadir error'}, 'Location', 'northeast', 'FontSize', 8);

subplot(3, 1, 2);
hold on;
if ~isempty(ec_idx)
    d_ec = diff([0; nom.in_eclipse > 0.5; 0]);
    ec_starts = find(d_ec == 1);
    ec_ends = find(d_ec == -1) - 1;
    for ei = 1:numel(ec_starts)
        xs = [t_min(ec_starts(ei)), t_min(ec_ends(ei)), t_min(ec_ends(ei)), t_min(ec_starts(ei))];
        ys = [-3.5, -3.5, 3.5, 3.5];
        patch(xs, ys, [0.92, 0.93, 0.97], 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end
att_err_deg = rad2deg(nom.att_err_rad);
att_sig_deg = rad2deg(sqrt(nom.cov_diag(:, 1:3)));
plot(t_min, att_err_deg(:, 1), '-', 'Color', c_blue, 'LineWidth', 1.1);
plot(t_min, att_err_deg(:, 2), '-', 'Color', c_green, 'LineWidth', 1.1);
plot(t_min, att_err_deg(:, 3), '-', 'Color', c_amber, 'LineWidth', 1.1);
plot(t_min, 3 * att_sig_deg(:, 1), '--', 'Color', c_red, 'LineWidth', 1.3);
plot(t_min, -3 * att_sig_deg(:, 1), '--', 'Color', c_red, 'LineWidth', 1.3, 'HandleVisibility', 'off');
grid on; box on;
xlim([0, t_min(end)]); ylim([-3.0, 3.0]);
ylabel('MEKF att error (deg)');
title(sprintf('B. MEKF 3-Axis Attitude Error & +/-3-sigma Envelope (Within 3-sigma: %.1f%%, Shaded = Eclipse)', 100 * r2.gate2c_within3_frac));
legend({'Axis X err', 'Axis Y err', 'Axis Z err', '+/- 3-sigma bound'}, 'Location', 'northeast', 'FontSize', 8);

subplot(3, 1, 3);
plot(t_min, nom.nees, '-', 'Color', c_purple, 'LineWidth', 1.0);
hold on;
yline(6.0, '--', 'Color', c_red, 'LineWidth', 1.4);
yline(r2.gate2c_mean_nees, '-', 'Color', c_blue, 'LineWidth', 1.4);
grid on; box on;
xlim([0, t_min(end)]); ylim([0, 20]);
xlabel('Time (min)');
ylabel('6-DOF NEES');
title(sprintf('C. Filter Consistency (Mean NEES = %.2f vs Ideal 6.0; Max |m| on Mag Sample = %.1e A m^2)', r2.gate2c_mean_nees, r2.gate2c_max_m_during_mag));
legend({'Instantaneous NEES', 'Ideal 6-DOF E[NEES]=6.0', sprintf('Mean NEES = %.2f', r2.gate2c_mean_nees)}, 'Location', 'northeast', 'FontSize', 8);
save_fig(f, fig_dir, 'fig03_part2_mission_mekf');

f = figure('Position', [100, 100, 1140, 360], 'Color', 'w');
mc = r2.mc;
subplot(1, 3, 1);
histogram(mc.detumble_min, 20, 'FaceColor', c_blue, 'EdgeColor', 'w', 'FaceAlpha', 0.85);
hold on;
xline(r2.gate2e_detumble_median_min, '--', 'Color', c_red, 'LineWidth', 1.8);
xline(r2.gate2e_detumble_p95_min, ':', 'Color', c_amber, 'LineWidth', 1.8);
grid on; box on;
xlabel('Detumbling time to < 1 deg/s (min)');
ylabel('Count (out of 200)');
title(sprintf('A. Detumble Time (Med %.1f, P95 %.1f m)', r2.gate2e_detumble_median_min, r2.gate2e_detumble_p95_min));

subplot(1, 3, 2);
histogram(mc.est_pointing_mean_deg, 20, 'FaceColor', c_green, 'EdgeColor', 'w', 'FaceAlpha', 0.85);
hold on;
xline(r2.gate2e_est_point_median_deg, '--', 'Color', c_red, 'LineWidth', 1.8);
grid on; box on;
xlabel('Mean estimated nadir error (deg)');
ylabel('Count (out of 200)');
title(sprintf('B. Est. Nadir Error (Med %.3f deg)', r2.gate2e_est_point_median_deg));

subplot(1, 3, 3);
histogram(100 * mc.wheel_margin_max, 20, 'FaceColor', c_purple, 'EdgeColor', 'w', 'FaceAlpha', 0.85);
hold on;
xline(100 * r2.gate2e_min_wheel_margin_max, '--', 'Color', c_red, 'LineWidth', 1.8);
grid on; box on;
xlabel('Wheel speed margin to 10k RPM (%)');
ylabel('Count (out of 200)');
title(sprintf('C. Wheel Margin (Min %.1f%%, 0/200 Fail)', 100 * r2.gate2e_min_wheel_margin_max));
save_fig(f, fig_dir, 'fig04_part2_montecarlo');

p3a = load(fullfile(data_dir, 'part3_question_a.mat'));
qa = p3a.res;

f = figure('Position', [100, 100, 1140, 440], 'Color', 'w');
subplot(1, 2, 1);
g_lt = qa.phase_gamma(qa.phase_gamma < 2.0);
s_lt = qa.phase_star(qa.phase_gamma < 2.0);
g_ge = qa.phase_gamma(qa.phase_gamma >= 2.0);
s_ge = qa.phase_star(qa.phase_gamma >= 2.0);
plot(qa.phase_gamma, (2/3) * qa.phase_gamma, ':', 'Color', c_gray, 'LineWidth', 1.4);
hold on;
plot(qa.phase_gamma, qa.phase_planar, '--', 'Color', c_amber, 'LineWidth', 1.8);
plot(qa.phase_gamma, qa.phase_constkg, '-.', 'Color', c_purple, 'LineWidth', 1.8);
plot(g_lt, s_lt, '-', 'Color', c_blue, 'LineWidth', 2.5);
plot(g_ge, s_ge, '-', 'Color', c_blue, 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot([2.0, 2.0], [1.0, 4/3], ':', 'Color', c_red, 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot(2.0, 4/3, 'o', 'MarkerSize', 7, 'MarkerEdgeColor', c_blue, 'MarkerFaceColor', 'w', 'LineWidth', 1.8, 'HandleVisibility', 'off');
plot(2.0, 1.0, 'o', 'MarkerSize', 7, 'MarkerEdgeColor', c_blue, 'MarkerFaceColor', c_blue, 'HandleVisibility', 'off');
plot(sqrt(27/8), sqrt(3/2), 's', 'MarkerSize', 7, 'MarkerEdgeColor', c_purple, 'MarkerFaceColor', c_purple, 'HandleVisibility', 'off');
text(2.05, 1.35, 'C* = 4/3 (unattained)', 'Color', c_blue, 'FontSize', 8.5, 'FontWeight', 'bold');
text(2.05, 1.03, '1/3 jump at \gamma = 2', 'Color', c_red, 'FontSize', 8.5);
text(0.82, 1.25, 'sqrt(3/2) at sqrt(27/8)', 'Color', c_purple, 'FontSize', 8.0);
grid on; box on;
xlim([0, 3.0]); ylim([0, 1.50]);
xlabel('Normalized gain \gamma = \kappa / W');
ylabel('Normalized decay rate \lambda / W');
title('A. Exact Phase Diagram of \Lambda^*(\kappa) (Theorems 1, 2, 4, 5)');
legend({'Trace ceiling 2\gamma/3 (Thm 1a)', 'Planar great circle (Thm 1b)', 'Constant-k_g optimum (Thm 4)', 'Exact supremum \Lambda^*(\kappa) (Thms 2 & 5)'}, 'Location', 'southeast', 'FontSize', 8);

subplot(1, 2, 2);
loglog(qa.sweep_516_kappa / qa.mean_motion, qa.sweep_516_lam / qa.mean_motion, '-', 'Color', c_blue, 'LineWidth', 2.3);
hold on;
loglog(qa.sweep_516_kappa / qa.mean_motion, qa.sweep_516_small_asymp / qa.mean_motion, '--', 'Color', c_green, 'LineWidth', 1.5);
loglog(qa.sweep_516_kappa / qa.mean_motion, qa.sweep_516_large_asymp / qa.mean_motion, '--', 'Color', c_red, 'LineWidth', 1.5);
xline(qa.kappa_floq_opt(5) / qa.mean_motion, ':', 'Color', c_blue, 'LineWidth', 1.4);
xline(qa.kappa_ag(5) / qa.mean_motion, ':', 'Color', c_amber, 'LineWidth', 1.4);
xline(200, ':', 'Color', c_red, 'LineWidth', 1.4);
text(2.8, 2.2, 'Floquet opt', 'Color', c_blue, 'FontSize', 8);
text(4.0, 0.30, 'AG2012', 'Color', c_amber, 'FontSize', 8);
text(28, 0.09, 'k=4e5 freezing tail', 'Color', c_red, 'FontSize', 8);
grid on; box on;
xlim([0.2, 300]); ylim([5e-3, 5]);
xlabel('Normalized gain \kappa / n (51.6 deg IGRF-13 LEO)');
ylabel('Floquet decay rate \lambda / n');
title('B. Real IGRF-13 Orbit Decay Curve & Theorem 3 Asymptotics');
legend({'Exact Floquet rate', 'Small-gain \kappa \lambda_{min}(M_P)', 'Large-gain S_v / \kappa (freezing)'}, 'Location', 'southwest', 'FontSize', 8);
save_fig(f, fig_dir, 'fig05_part3_sharp_phase_diagram');

f = figure('Position', [100, 100, 1140, 420], 'Color', 'w');
subplot(1, 2, 1);
plot(qa.inc_deg, qa.lam_floq_opt / qa.mean_motion, '-o', 'Color', c_blue, 'LineWidth', 2.1, 'MarkerSize', 5);
hold on;
plot(qa.inc_deg, qa.lam_ag / qa.mean_motion, '-s', 'Color', c_red, 'LineWidth', 1.9, 'MarkerSize', 5);
plot(qa.inc_deg, qa.lam_spec_rule / qa.mean_motion, '-^', 'Color', c_green, 'LineWidth', 1.8, 'MarkerSize', 5);
plot(qa.inc_deg, qa.lam_speed_matched / qa.mean_motion, '--d', 'Color', c_purple, 'LineWidth', 1.6, 'MarkerSize', 5);
grid on; box on;
xlim([10, 97.4]); ylim([0, 2.6]);
xlabel('Orbit inclination i (deg, 500 km IGRF-13)');
ylabel('Normalized Floquet decay rate \lambda / n');
title('A. LEO Orbit Floquet Decay Rate Across Inclinations');
legend({'Floquet-optimal constant \kappa*', 'Avanzini-Giulietti (2012)', 'Zero-param spectral rule \kappa_{spec}', 'Speed-matched \kappa(t) \propto |b''(t)|'}, 'Location', 'northwest', 'FontSize', 8);

subplot(1, 2, 2);
K_vals = logspace(log10(2.5), log10(150), 120);
lam_const = 0.5 * K_vals - sqrt(0.25 * K_vals.^2 - 1);
lam_bound = (2 / pi) * log(K_vals / exp(1)) - (8 * (log(K_vals)).^2) ./ (pi^2 * K_vals);
lam_exact_thm6 = zeros(size(K_vals));
for ik = 1:numel(K_vals)
    Kv = K_vals(ik);
    if Kv >= exp(1)
        tau_v = log(Kv^2 - 4) / Kv;
        lam_exact_thm6(ik) = 0.5 * log(Kv^2 - 4) / (pi / 2 + tau_v);
    else
        tau_v = 1 / (2 * Kv);
        lam_exact_thm6(ik) = 0.25 / (pi / 2 + tau_v);
    end
end
semilogx(K_vals, lam_exact_thm6, '-', 'Color', c_blue, 'LineWidth', 2.2);
hold on;
semilogx(K_vals, max(lam_bound, 0), '--', 'Color', c_green, 'LineWidth', 1.8);
semilogx(K_vals, lam_const, '-', 'Color', c_red, 'LineWidth', 2.0);
K_pts = [8, 16, 32, 64, 128];
lam_pts = zeros(size(K_pts));
for ip = 1:numel(K_pts)
    Kv = K_pts(ip);
    A_on = [0, 1; -1, -Kv];
    best_r = 0;
    for phi_off = linspace(0.30, pi / 2, 50)
        R_off = [cos(phi_off), sin(phi_off); -sin(phi_off), cos(phi_off)];
        tau_list = [log(Kv^2 - 4) / Kv, logspace(-2.2, 0.2, 120)];
        for tau_on = tau_list
            M2 = expm(tau_on * A_on) * R_off;
            rho2 = max(abs(eig(M2)));
            rho3 = exp(-Kv * tau_on);
            r_val = -log(max(rho2, rho3)) / (phi_off + tau_on);
            if r_val > best_r
                best_r = r_val;
            end
        end
    end
    lam_pts(ip) = best_r;
end
semilogx(K_pts, lam_pts, 'o', 'Color', c_purple, 'MarkerFaceColor', c_purple, 'MarkerSize', 6);
grid on; box on;
xlim([2.5, 150]); ylim([0, 3.7]);
xlabel('Peak gain ratio K = \kappa_{max} / W (log scale)');
ylabel('Normalized decay rate \lambda / W');
title('B. Theorem 6: Pulsed ON/OFF Gain Breaks 1/K Freezing');
legend({'Theorem 6 explicit pulsed rate', 'Proven lower bound (2/\pi)ln(K/e) - O(ln^2K/K)', 'Constant gain (O(1/K) freezing)', 'Optimized duty-cycle numerics'}, 'Location', 'northwest', 'FontSize', 8);
save_fig(f, fig_dir, 'fig06_part3_orbits_and_pulsed');

p3b = load(fullfile(data_dir, 'part3_detumble_benchmark.mat'));
bm = p3b.res;
short_names = {'AG2012', 'Inv-Lov 2020', 'Willis 2024', 'QA Floquet M=J', 'QA Pulsed'};
colors_5 = [c_red; c_purple; c_amber; c_blue; c_green];

f = figure('Position', [100, 100, 1140, 420], 'Color', 'w');
subplot(1, 2, 1);
hold on;
for lid = 1:5
    vals = sort(bm.t_det_min(:, lid));
    cdf_y = (1:numel(vals))' / numel(vals);
    plot(vals, 100 * cdf_y, '-', 'Color', colors_5(lid, :), 'LineWidth', 2.0);
end
xline(mean(bm.ocp_t_min_l2_min(1:4)), '--', 'Color', c_gray, 'LineWidth', 1.4);
grid on; box on;
xlim([0, 100]); ylim([0, 100]);
xlabel('Detumbling time to < 1 deg/s (min)');
ylabel('Empirical CDF across 200 MC runs (%)');
title('A. 200-Run Realistic Monte Carlo Detumbling CDF');
legend([short_names, {'CasADi min-time L2 mean (51.6/97.4)'}], 'Location', 'southeast', 'FontSize', 8);

subplot(1, 2, 2);
med_t = median(bm.t_det_min, 1);
p95_t = prctile(bm.t_det_min, 95, 1);
mean_e = mean(bm.energy_am2s, 1);
hold on;
for lid = 1:5
    scatter(mean_e(lid), med_t(lid), 120, colors_5(lid, :), 'filled', 'MarkerEdgeColor', 'k');
    text(mean_e(lid) + 0.25, med_t(lid) + 0.4, sprintf('%s\n(%.1f m, P95 %.1f)', short_names{lid}, med_t(lid), p95_t(lid)), 'FontSize', 8);
end
grid on; box on;
xlim([3.0, 15.5]); ylim([34, 63]);
xlabel('Mean magnetic control energy \int |m|^2 dt (A^2 m^4 s)');
ylabel('Median detumbling time (min)');
title('B. Detumbling Speed vs Control Energy Pareto Front');
save_fig(f, fig_dir, 'fig07_part3_benchmark_mc');

p3m = load(fullfile(data_dir, 'part3_magnetic_pointing.mat'));
mp = p3m.res;

f = figure('Position', [100, 100, 1100, 420], 'Color', 'w');
subplot(1, 2, 1);
th_c = linspace(0, 2 * pi, 200);
plot(cos(th_c), sin(th_c), '--', 'Color', c_gray, 'LineWidth', 1.4);
hold on;
plot(real(mp.floquet_mults), imag(mp.floquet_mults), 'o', 'Color', c_blue, 'MarkerFaceColor', c_blue, 'MarkerSize', 7);
axis equal; grid on; box on;
xlim([-1.15, 1.15]); ylim([-1.15, 1.15]);
xlabel('Re(\mu_i)');
ylabel('Im(\mu_i)');
title(sprintf('A. Magnetic-Only PLQR Floquet Multipliers (max |\\mu| = %.5f < 1)', mp.max_floquet_mag));
text(-0.85, 0.78, sprintf('DPRE sweeps: %d\nRel diff: %.1e\nN=300 vs 600: %.2e', mp.dpre_sweeps, mp.dpre_rel_diff, mp.floquet_step_err), 'BackgroundColor', 'w', 'EdgeColor', c_gray, 'FontSize', 8.5);

subplot(1, 2, 2);
t_orb_axis = mp.t_s / mp.orbit_period_s;
semilogy(t_orb_axis, max(mp.plqr_err_deg, 1e-4), '-', 'Color', c_blue, 'LineWidth', 2.0);
hold on;
semilogy(t_orb_axis, max(mp.mpc_err_deg, 1e-4), '-', 'Color', c_green, 'LineWidth', 2.0);
grid on; box on;
xlim([0, mp.n_orbits_sim]); ylim([1e-4, 80]);
xlabel('Orbits (500 km, 70 deg IGRF-13, wheel failure)');
ylabel('Attitude error (deg, log scale)');
title('B. 5-Orbit Nonlinear Quaternion Stabilization from 55 deg');
legend({sprintf('Periodic LQR (E = %.2f A^2 m^4 s)', mp.plqr_energy), sprintf('CasADi/qpOASES MPC (E = %.2f A^2 m^4 s)', mp.mpc_energy)}, 'Location', 'southwest', 'FontSize', 8.5);
save_fig(f, fig_dir, 'fig08_part3_magnetic_pointing');

fprintf('Generated all 8 publication figures in %s\n', fig_dir);
end

function save_fig(f, fig_dir, base_name)
exportgraphics(f, fullfile(fig_dir, [base_name '.png']), 'Resolution', 300);
exportgraphics(f, fullfile(fig_dir, [base_name '.pdf']), 'ContentType', 'vector');
close(f);
end
