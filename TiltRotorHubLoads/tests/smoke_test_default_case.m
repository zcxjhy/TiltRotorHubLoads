function smoke_test_default_case()
%SMOKE_TEST_DEFAULT_CASE Run a minimal end-to-end workflow check.
% Inputs:
%   None.
% Outputs:
%   None. This function raises an assertion error on failure.
% Units:
%   Not applicable. This is a structural integration test.

setup_project_paths();

cfg = default_config();
cfg.output.saveResults = false;

caseResults = run_case(cfg, struct("verbose", false));
assert(isfield(caseResults, "harmonics"), "run_case() did not return harmonic results.");
assert(isequal(caseResults.harmonics.orders, 0:6), "Harmonic orders do not match 0P:6P.");
assert(all(size(caseResults.loadHistory.loads_N_Nm) > 0), "Hub load history is empty.");
assert(isfield(caseResults.stateHistory, "bladeGeneralizedAeroLoads_Nm"), "State history is missing blade generalized aerodynamic loads.");
assert(isfield(caseResults.stateHistory, "hubLoadHistory"), "State history is missing hub load history.");
assert(strcmp(caseResults.loadHistory.referenceFrame, "shaft_fixed_nonrotating_frame_S"), "Hub loads are not tagged in the expected frame.");
assert(all(abs(caseResults.loadHistory.thrust_N + caseResults.loadHistory.loads_N_Nm(3, :)) < 1.0e-10), ...
    "Hub-load thrust does not satisfy thrust = -Fz_S.");
assert(isfield(caseResults, "summary"), "run_case() did not return summary data.");

trimResults = run_trim_case(cfg, struct("verbose", false));
assert(isfield(trimResults, "finalCaseResults"), "run_trim_case() did not return final case results.");
assert(~isempty(trimResults.iterationHistory) || trimResults.converged, "Trim loop did not record iterations.");
assert(isfield(trimResults, "summary"), "run_trim_case() did not return summary data.");

disp("Smoke test passed.");
end
