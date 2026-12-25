function reproduce_all(num_mc_runs)
if nargin < 1
    num_mc_runs = 200;
end
repo_root = fileparts(mfilename('fullpath'));
addpath(repo_root);
addpath(fullfile(repo_root, 'src'));
addpath(fullfile(repo_root, 'tests'));

fprintf('=== 1. Rebuilding and verifying Part 1 models ===\n');
build_bdot_detumble(struct());
build_adcs_nadir(struct());
build_rwa_pointing(struct());
run_part1_verification();

fprintf('\n=== 2. Rebuilding and verifying Part 2 realistic 1U ADCS (%d MC runs) ===\n', num_mc_runs);
build_realistic_adcs(struct(), false);
run_part2_verification(num_mc_runs);

fprintf('\n=== 3. Running Part 3 research computations ===\n');
part3_question_a_orbits();
part3_detumble_benchmark(num_mc_runs);
part3_magnetic_only_pointing();

fprintf('\n=== 4. Exporting Part 4 animation trajectories ===\n');
export_animation_data();
export_cinema_data();

fprintf('\n=== 5. Regenerating all report figures ===\n');
generate_all_figures();

fprintf('\n=== 6. Running automated gate test suite ===\n');
run_all_gates(false);
fprintf('\nAll models, simulations, data exports, figures, and gates completed.\n');
end
