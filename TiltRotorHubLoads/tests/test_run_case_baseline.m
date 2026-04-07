function test_run_case_baseline()
%TEST_RUN_CASE_BASELINE Verify that the baseline case runs end-to-end.
% Inputs:
%   None.
% Outputs:
%   None. Raises an assertion error on failure.
% Units:
%   Not applicable beyond the units already defined in the project.

setup_project_paths();

cfg = default_config();
cfg.output.saveResults = false;

results = run_case(cfg, struct("verbose", false));

assert(isfield(results, "stateHistory"), "run_case() did not return state history.");
assert(isfield(results, "loadHistory"), "run_case() did not return load history.");
assert(isfield(results, "harmonics"), "run_case() did not return harmonics.");
assert(isfield(results, "summary"), "run_case() did not return the summary struct.");
assert(isfield(results.summary.loads.byComponent, "Fz"), "Summary struct is missing Fz mean load.");
assert(all(size(results.loadHistory.loads_N_Nm, 1) == 6), "Hub load vector does not contain six components.");
assert(numel(results.harmonics.orders) == 7, "Harmonic order vector should contain 0P to 6P.");
assert(strcmp(results.loadHistory.referenceFrame, "shaft_fixed_nonrotating_frame_S"), "Unexpected load reference frame.");
assert(all(abs(results.loadHistory.thrust_N + results.loadHistory.loads_N_Nm(3, :)) < 1.0e-10), ...
    "Thrust is not consistent with thrust = -Fz_S.");
assert(all(isfinite(results.harmonics.amplitudes(:))), "Non-finite harmonic amplitudes detected.");

disp("test_run_case_baseline passed.");
end
