function summary = run_all_gates(rerun_sims)
if nargin < 1
    rerun_sims = false;
end
tests_dir = fileparts(mfilename('fullpath'));
repo_root = fileparts(tests_dir);
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
data_dir = fullfile(repo_root, 'data');

if rerun_sims
    run_part1_verification();
    run_part2_verification(200);
    part3_question_a_orbits();
    part3_detumble_benchmark(200);
    part3_magnetic_only_pointing();
    export_animation_data();
end

p1 = load(fullfile(data_dir, 'part1_results.mat'));
r1 = p1.results;
p2 = load(fullfile(data_dir, 'part2_results.mat'));
r2 = p2.results;
p3a = load(fullfile(data_dir, 'part3_question_a.mat'));
qa = p3a.res;
p3b = load(fullfile(data_dir, 'part3_detumble_benchmark.mat'));
bm = p3b.res;
p3m = load(fullfile(data_dir, 'part3_magnetic_pointing.mat'));
mp = p3m.res;
anim_file = load(fullfile(data_dir, 'animation_scenes.mat'));
anim = anim_file.anim;

checks = {};
checks(end + 1, :) = {'Gate 1A: Fixed-field reproduction (4+ digits)', r1.fixed_gate_pass, sprintf('sim=%.6f vs exact=%.6f rad/s', r1.fixed_wend_rad_s, r1.fixed_expected_rad_s)};
checks(end + 1, :) = {'Gate 1B: Tilted-dipole AG2012 detumble', r1.detumble_gate_pass, sprintf('end=%.4f deg/s, t<1deg/s=%.1f min', r1.detumble_51p6_end_deg_s, r1.detumble_51p6_t1_min)};
checks(end + 1, :) = {'Gate 1B-Table: 7-case tilted-dipole trend', r1.table_gate_pass, sprintf('51.6/4e5=%.2f deg/s, 51.6/6e3=%.2f deg/s', r1.table_rate_90_deg_s(1), r1.table_rate_90_deg_s(3))};
checks(end + 1, :) = {'Gate 1C: Nadir relative-rate fix (<0.01 deg)', r1.nadir_gate_pass, sprintf('abs=%.4f deg, rel=%.6f deg, wheel %.2f->%.4f', r1.nadir_abs_steady_deg, r1.nadir_rel_steady_deg, r1.nadir_wheel_start_norm, r1.nadir_wheel_end_norm)};
checks(end + 1, :) = {'Gate 1D: RWA momentum conservation', r1.rwa_gate_pass, sprintf('rel_drift=%.3e', r1.rwa_momentum_drift)};

checks(end + 1, :) = {'Gate 2A: Part 2 ideal match to Part 1', r2.gate2a_pass, sprintf('diff=%.4f deg/s', r2.gate2a_diff_deg_s)};
checks(end + 1, :) = {'Gate 2B: Asymmetric torque-free conservation', r2.gate2b_pass, sprintf('KE=%.2e, |H|=%.2e', r2.gate2b_ke_rel_drift, r2.gate2b_H_rel_drift)};
checks(end + 1, :) = {'Gate 2C: MEKF consistency & MTQ blanking', r2.gate2c_pass, sprintf('3sig=%.1f%%, NEES=%.2f, max|m|@mag=%.1e', 100*r2.gate2c_within3_frac, r2.gate2c_mean_nees, r2.gate2c_max_m_during_mag)};
checks(end + 1, :) = {'Gate 2D: Manual Simulink open & run', r2.gate2d_pass, sprintf('end=%.3f deg/s, max|m|@mag=%.1e', r2.gate2d_slx_end_rate_deg_s, r2.gate2d_slx_max_m_on_mag)};
checks(end + 1, :) = {'Gate 2E: 200-run realistic Monte Carlo', r2.gate2e_pass, sprintf('failed=%d/200, med_det=%.1f m, est_pt=%.3f deg, min_margin=%.1f%%', r2.gate2e_num_failed, r2.gate2e_detumble_median_min, r2.gate2e_est_point_median_deg, 100*r2.gate2e_min_wheel_margin_max)};

qa_ok = all(qa.lam_floq_opt >= qa.lam_ag - 1e-6) && (max(qa.phase_star) > 1.30) && (qa.phase_star(find(qa.phase_gamma >= 2.0, 1)) <= 1.0001);
checks(end + 1, :) = {'Gate 3A: Question A sharp 4/3 & orbit Floquet', qa_ok, sprintf('51.6 AG=%.3fn vs Floq=%.3fn, 97.4 AG=%.3fn vs Floq=%.3fn', qa.lam_ag(5)/qa.mean_motion, qa.lam_floq_opt(5)/qa.mean_motion, qa.lam_ag(10)/qa.mean_motion, qa.lam_floq_opt(10)/qa.mean_motion)};

bm_ok = (bm.num_mc >= 200) && all(sum(isnan(bm.t_det_min), 1) == 0) && (median(bm.t_det_min(:, 4)) < median(bm.t_det_min(:, 1)));
checks(end + 1, :) = {'Gate 3B: 200-run 5-law benchmark & CasADi OCP', bm_ok, sprintf('AG=%.2fm, IL=%.2fm, Willis=%.2fm, QA=%.2fm', median(bm.t_det_min(:,1)), median(bm.t_det_min(:,2)), median(bm.t_det_min(:,3)), median(bm.t_det_min(:,4)))};

mp_ok = mp.floquet_stable && (mp.plqr_final_err_deg < 0.05) && (mp.mpc_final_err_deg < 0.05) && (mp.mpc_energy < mp.plqr_energy);
checks(end + 1, :) = {'Gate 3C: Magnetic-only PLQR/MPC & Floquet', mp_ok, sprintf('max|mu|=%.5f, PLQR=%.4f deg (E=%.2f), MPC=%.4f deg (E=%.2f)', mp.max_floquet_mag, mp.plqr_final_err_deg, mp.plqr_energy, mp.mpc_final_err_deg, mp.mpc_energy)};

s2_ok = anim.scene2.desat_triggered && (sum(anim.scene2.in_eclipse > 0.5) > 20) && (max(abs(vecnorm(anim.scene2.q, 2, 2) - 1)) < 1e-8);
checks(end + 1, :) = {'Gate 4A: Animation data fidelity & full mission', s2_ok, sprintf('desat=%d, eclipse_pts=%d', anim.scene2.desat_triggered, sum(anim.scene2.in_eclipse > 0.5))};

fprintf('\n================ AUTOMATED GATE VERIFICATION SUITE ================\n');
n_pass = 0;
for i = 1:size(checks, 1)
    st = 'FAIL';
    if checks{i, 2}
        st = 'PASS';
        n_pass = n_pass + 1;
    end
    fprintf('[%s] %-46s | %s\n', st, checks{i, 1}, checks{i, 3});
end
fprintf('===================================================================\n');
fprintf('TOTAL: %d / %d GATES PASSED\n', n_pass, size(checks, 1));

summary = struct('checks', {checks}, 'passed', n_pass, 'total', size(checks, 1), 'all_passed', n_pass == size(checks, 1));
assert(summary.all_passed, 'One or more verification gates failed.');
end
