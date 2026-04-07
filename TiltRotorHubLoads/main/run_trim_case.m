function trimResults = run_trim_case(caseConfig, options)
%RUN_TRIM_CASE Execute the outer trim loop and return the trimmed case result.
% Inputs:
%   caseConfig [struct] Full analysis configuration. Units follow default_config().
%   options [struct] Runtime flags. Supported field:
%       .verbose [-] True to print a short summary.
% Outputs:
%   trimResults [struct] Trim solution and final case outputs.
%       .trimmedConfig [struct] Configuration after trim control updates.
%       .finalCaseResults [struct] Final run_case output at the trimmed condition.
%       .iterationHistory [struct array] Trim residual history.
%       .converged [logical] True when trim tolerances are met.
%       .statusMessage [char] Human-readable trim status.

setup_project_paths();

if nargin < 1 || isempty(caseConfig)
    cfg = default_config();
else
    cfg = caseConfig;
end

if nargin < 2 || isempty(options)
    options = struct();
end

if ~isfield(options, "verbose")
    options.verbose = true;
end

trimResults = solve_trim_controls(cfg, options);
[summaryText, summaryStruct] = format_results_summary(trimResults.trimmedConfig, ...
    trimResults.finalCaseResults.harmonics, ...
    struct( ...
        "operatingState", trimResults.finalCaseResults.operatingState, ...
        "trim", trimResults, ...
        "loadHistory", trimResults.finalCaseResults.loadHistory));
trimResults.summary = summaryStruct;
trimResults.finalCaseResults.summary = summaryStruct;

if options.verbose
    fprintf("%s\n", trimResults.statusMessage);
    fprintf("%s\n", summaryText);
end
end
