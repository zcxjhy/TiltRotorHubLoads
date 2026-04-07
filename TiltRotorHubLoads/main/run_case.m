function results = run_case(caseConfig, options)
%RUN_CASE Execute one tiltrotor hub-load analysis case without trim updates.
% Inputs:
%   caseConfig [struct] Full analysis configuration. Units follow default_config().
%   options [struct] Runtime flags. Supported field:
%       .verbose [-] True to print a short summary.
% Outputs:
%   results [struct] Case analysis outputs.
%       .config [struct] Resolved configuration.
%       .model [struct] Reduced-order vehicle model.
%       .operatingState [struct] Derived flight and rotor state.
%       .stateHistory [struct] Periodic modal response history.
%       .loadHistory [struct] Hub load time history. Units: [N; N; N; N*m; N*m; N*m].
%       .harmonics [struct] Harmonic coefficients for orders 0P to 6P.
%       .summary [struct] Stable summary fields for reporting and downstream use.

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

vehicleModel = build_vehicle_model(cfg);
operatingState = compute_operating_state(cfg, vehicleModel);
stateHistory = run_periodic_response(cfg, vehicleModel, operatingState);
if isfield(stateHistory, "hubLoadHistory")
    loadHistory = stateHistory.hubLoadHistory;
else
    loadHistory = extract_hub_loads(cfg, vehicleModel, operatingState, stateHistory);
end
harmonics = compute_harmonics(cfg, loadHistory);
[summaryText, summaryStruct] = format_results_summary(cfg, harmonics, ...
    struct("operatingState", operatingState, "loadHistory", loadHistory));

results.config = cfg;
results.model = vehicleModel;
results.operatingState = operatingState;
results.stateHistory = stateHistory;
results.loadHistory = loadHistory;
results.harmonics = harmonics;
results.summary = summaryStruct;

if cfg.output.saveResults
    save(cfg.output.resultsFile, "results");
end

if options.verbose
    fprintf("%s\n", summaryText);
end
end
