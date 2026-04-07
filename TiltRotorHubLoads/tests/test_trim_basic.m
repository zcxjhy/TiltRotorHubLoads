function test_trim_basic()
%TEST_TRIM_BASIC Verify that the trim loop runs and reduces residuals.
% Inputs:
%   None.
% Outputs:
%   None. Raises an assertion error on failure.
% Units:
%   Not applicable beyond the units already defined in the project.

setup_project_paths();

baseCfg = default_config();
baseCfg.output.saveResults = false;
baseCfg.trim.enable = false;
baselineResults = run_case(baseCfg, struct("verbose", false));

cfg = default_config();
cfg.output.saveResults = false;
cfg.controls.collective_deg = cfg.controls.collective_deg + 0.4;
cfg.controls.lateralCyclic_deg = cfg.controls.lateralCyclic_deg + 0.2;
cfg.controls.longitudinalCyclic_deg = cfg.controls.longitudinalCyclic_deg - 0.2;
cfg.trim.targetValues = [
    baselineResults.harmonics.meanValues(3)
    baselineResults.harmonics.meanValues(4)
    baselineResults.harmonics.meanValues(5)
    ];
cfg.trim.maxIterations = 5;

trimResults = run_trim_case(cfg, struct("verbose", false));

assert(isfield(trimResults, "trimResidual"), "Trim output is missing the final residual.");
assert(~isempty(trimResults.iterationHistory), "Trim iteration history is empty.");
assert(all(isfinite(trimResults.trimResidual)), "Trim residual contains non-finite values.");
assert(strcmp(trimResults.outputReferenceFrame, "shaft_fixed_nonrotating_frame_S"), ...
    "Trim result is not tagged with the frozen S-frame output convention.");
assert(norm(trimResults.trimResidual) <= norm(trimResults.iterationHistory(1).residual) + 1.0e-9, ...
    "Trim loop did not reduce the residual norm.");

disp("test_trim_basic passed.");
end
