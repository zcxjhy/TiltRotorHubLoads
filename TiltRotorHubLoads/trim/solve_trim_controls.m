function trimSolution = solve_trim_controls(cfg, options)
%SOLVE_TRIM_CONTROLS Trim collective and cyclic controls with a Newton-like loop.
% Inputs:
%   cfg [struct] Full analysis configuration.
%   options [struct] Runtime flags. Supported field:
%       .verbose [-] Accepted for interface consistency.
% Outputs:
%   trimSolution [struct] Trim outputs.
%       .trimmedConfig [struct] Configuration after trim control updates
%       .finalCaseResults [struct] Final case result from run_case()
%       .iterationHistory [struct array] Per-iteration controls, responses,
%           residuals, Jacobians, and update steps
%       .trimResidual [vector] Final trim residual in target-channel units
%       .converged [logical] True when all residuals meet tolerance
%       .statusMessage [char] Human-readable trim summary
%
% Default trim targets in shaft-fixed non-rotating frame S:
%   - target Fz_0P_N or thrust_0P_N, where thrust = -Fz_S
%   - target Mx_0P_Nm = 0
%   - target My_0P_Nm = 0

if nargin < 2 || isempty(options)
    options = struct();
end

if ~isfield(options, "verbose")
    options.verbose = true;
end

trimmedConfig = cfg;
iterationHistory = repmat(struct( ...
    "iteration", 0, ...
    "controls_deg", zeros(3, 1), ...
    "response", zeros(3, 1), ...
    "residual", zeros(3, 1), ...
    "residualNorm", 0.0, ...
    "jacobian", zeros(3, 3), ...
    "controlUpdate_deg", zeros(3, 1), ...
    "converged", false), 0, 1);

targetChannels = string(cfg.trim.targetChannels(:));
targetValues = cfg.trim.targetValues(:);
residualTolerance = cfg.trim.residualTolerance(:);
controlFields = string(cfg.trim.controlFields(:));

if ~cfg.trim.enable
    finalCaseResults = local_run_case_for_trim(trimmedConfig);
    finalResponse = local_extract_trim_response(finalCaseResults, targetChannels);
    trimSolution = local_build_solution(trimmedConfig, finalCaseResults, iterationHistory, ...
        finalResponse - targetValues, finalResponse, true, targetChannels, targetValues, residualTolerance, ...
        "Trim disabled. Returned the untrimmed case output.");
    return;
end

converged = false;
finalCaseResults = struct();
finalResponse = nan(numel(targetChannels), 1);
finalResidual = nan(numel(targetChannels), 1);
lastJacobian = cfg.trim.sensitivityMatrix;

for iterationIndex = 1:cfg.trim.maxIterations
    caseResults = local_run_case_for_trim(trimmedConfig);
    response = local_extract_trim_response(caseResults, targetChannels);
    residual = response - targetValues;
    residualNorm = norm(residual);

    if cfg.trim.useFiniteDifferenceJacobian
        jacobian = local_estimate_jacobian(trimmedConfig, caseResults, targetChannels, controlFields, cfg.trim.finiteDifferenceStep_deg(:));
    else
        jacobian = cfg.trim.sensitivityMatrix;
    end
    lastJacobian = jacobian;

    iterationHistory(iterationIndex).iteration = iterationIndex;
    iterationHistory(iterationIndex).controls_deg = local_get_controls(trimmedConfig, controlFields);
    iterationHistory(iterationIndex).response = response;
    iterationHistory(iterationIndex).residual = residual;
    iterationHistory(iterationIndex).residualNorm = residualNorm;
    iterationHistory(iterationIndex).jacobian = jacobian;

    if all(abs(residual) <= residualTolerance)
        converged = true;
        iterationHistory(iterationIndex).controlUpdate_deg = zeros(numel(controlFields), 1);
        iterationHistory(iterationIndex).converged = true;
        finalCaseResults = caseResults;
        finalResponse = response;
        finalResidual = residual;
        break;
    end

    controlUpdate_deg = local_compute_newton_step(jacobian, residual, cfg.trim.controlUpdateGain, ...
        cfg.trim.newtonRegularization, cfg.trim.maxControlUpdate_deg(:));
    trimmedConfig = local_apply_control_update(trimmedConfig, controlFields, controlUpdate_deg);

    iterationHistory(iterationIndex).controlUpdate_deg = controlUpdate_deg;
    iterationHistory(iterationIndex).converged = false;
    finalCaseResults = caseResults;
    finalResponse = response;
    finalResidual = residual;
end

if ~converged
    finalCaseResults = local_run_case_for_trim(trimmedConfig);
    finalResponse = local_extract_trim_response(finalCaseResults, targetChannels);
    finalResidual = finalResponse - targetValues;
end

statusMessage = local_build_status_message(converged, numel(iterationHistory), finalResidual, residualTolerance);
trimSolution = local_build_solution(trimmedConfig, finalCaseResults, iterationHistory, ...
    finalResidual, finalResponse, converged, targetChannels, targetValues, residualTolerance, statusMessage);
trimSolution.jacobianFinal = lastJacobian;
end

function caseResults = local_run_case_for_trim(cfg)
%LOCAL_RUN_CASE_FOR_TRIM Run one case silently for the trim loop.
% Inputs:
%   cfg [struct] Case configuration.
% Outputs:
%   caseResults [struct] Output from run_case().

innerCfg = cfg;
innerCfg.output.saveResults = false;
caseResults = run_case(innerCfg, struct("verbose", false));
end

function response = local_extract_trim_response(caseResults, targetChannels)
%LOCAL_EXTRACT_TRIM_RESPONSE Map configured target channels to response values.
% Inputs:
%   caseResults [struct] Output from run_case().
%   targetChannels [string array] Target channel labels.
% Outputs:
%   response [vector] Response values in the same order as targetChannels.
%
% Convention:
%   The mean loads are read from the final default S-frame load vector
%   [Fx_S; Fy_S; Fz_S; Mx_S; My_S; Mz_S]. Engineering thrust is -Fz_S.

response = zeros(numel(targetChannels), 1);
meanLoads = caseResults.harmonics.meanValues;

for channelIndex = 1:numel(targetChannels)
    channelLabel = lower(char(targetChannels(channelIndex)));

    switch channelLabel
        case {'fz_0p_n', 'fz', 'force_z'}
            response(channelIndex) = meanLoads(3);
        case {'thrust_0p_n', 'thrust_n', 'target_thrust'}
            response(channelIndex) = -meanLoads(3);
        case {'mx_0p_nm', 'mx', 'moment_x'}
            response(channelIndex) = meanLoads(4);
        case {'my_0p_nm', 'my', 'moment_y'}
            response(channelIndex) = meanLoads(5);
        case {'fx_0p_n', 'fx'}
            response(channelIndex) = meanLoads(1);
        case {'fy_0p_n', 'fy'}
            response(channelIndex) = meanLoads(2);
        case {'mz_0p_nm', 'mz'}
            response(channelIndex) = meanLoads(6);
        otherwise
            error("Unsupported trim target channel '%s'.", targetChannels(channelIndex));
    end
end
end

function jacobian = local_estimate_jacobian(cfg, baseCaseResults, targetChannels, controlFields, finiteDifferenceStep_deg)
%LOCAL_ESTIMATE_JACOBIAN Estimate trim sensitivities by forward finite differences.
% Inputs:
%   cfg [struct] Current trim configuration.
%   baseCaseResults [struct] Baseline case output at the current controls.
%   targetChannels [string array] Response channel labels.
%   controlFields [string array] Control-field names in cfg.controls.
%   finiteDifferenceStep_deg [vector] Perturbation sizes in [deg].
% Outputs:
%   jacobian [Nresponse x Ncontrol] Numerical sensitivity matrix.

baseResponse = local_extract_trim_response(baseCaseResults, targetChannels);
nResponses = numel(targetChannels);
nControls = numel(controlFields);
jacobian = zeros(nResponses, nControls);

for controlIndex = 1:nControls
    perturbation_deg = finiteDifferenceStep_deg(controlIndex);
    perturbedCfg = cfg;
    perturbedCfg.controls.(controlFields(controlIndex)) = ...
        perturbedCfg.controls.(controlFields(controlIndex)) + perturbation_deg;

    perturbedResults = local_run_case_for_trim(perturbedCfg);
    perturbedResponse = local_extract_trim_response(perturbedResults, targetChannels);
    jacobian(:, controlIndex) = (perturbedResponse - baseResponse) / perturbation_deg;
end
end

function controlUpdate_deg = local_compute_newton_step(jacobian, residual, gain, regularization, maxControlUpdate_deg)
%LOCAL_COMPUTE_NEWTON_STEP Compute a damped Newton-like control update.
% Inputs:
%   jacobian [Nr x Nc] Trim Jacobian in response-units/deg.
%   residual [Nr x 1] Response residual.
%   gain [-] Scalar damping gain.
%   regularization [-] Tikhonov regularization parameter.
%   maxControlUpdate_deg [Nc x 1] Per-control update limits in [deg].
% Outputs:
%   controlUpdate_deg [Nc x 1] Control increment in [deg].

nControls = size(jacobian, 2);
regularizedMatrix = jacobian.' * jacobian + regularization * eye(nControls);
controlUpdate_deg = -gain * (regularizedMatrix \ (jacobian.' * residual));

for controlIndex = 1:nControls
    controlUpdate_deg(controlIndex) = min(max(controlUpdate_deg(controlIndex), -maxControlUpdate_deg(controlIndex)), ...
        maxControlUpdate_deg(controlIndex));
end
end

function controls_deg = local_get_controls(cfg, controlFields)
%LOCAL_GET_CONTROLS Return configured trim controls in [deg].

controls_deg = zeros(numel(controlFields), 1);
for controlIndex = 1:numel(controlFields)
    controls_deg(controlIndex) = cfg.controls.(controlFields(controlIndex));
end
end

function cfg = local_apply_control_update(cfg, controlFields, controlUpdate_deg)
%LOCAL_APPLY_CONTROL_UPDATE Apply a control increment in [deg].

for controlIndex = 1:numel(controlFields)
    cfg.controls.(controlFields(controlIndex)) = cfg.controls.(controlFields(controlIndex)) + controlUpdate_deg(controlIndex);
end
end

function statusMessage = local_build_status_message(converged, iterationCount, finalResidual, residualTolerance)
%LOCAL_BUILD_STATUS_MESSAGE Format a compact trim status message.

if converged
    statusMessage = sprintf("Trim converged in %d iteration(s). Final residual norm: %.3f.", ...
        iterationCount, norm(finalResidual));
else
    statusMessage = sprintf(['Trim did not converge within %d iteration(s). ' ...
        'Final residual norm: %.3f. Tolerances: [%.3f, %.3f, %.3f].'], ...
        iterationCount, norm(finalResidual), residualTolerance(1), residualTolerance(2), residualTolerance(3));
end
end

function trimSolution = local_build_solution(trimmedConfig, finalCaseResults, iterationHistory, ...
    finalResidual, finalResponse, converged, targetChannels, targetValues, residualTolerance, statusMessage)
%LOCAL_BUILD_SOLUTION Assemble the trim output structure.

trimSolution.trimmedConfig = trimmedConfig;
trimSolution.finalCaseResults = finalCaseResults;
trimSolution.iterationHistory = iterationHistory;
trimSolution.targetChannels = targetChannels;
trimSolution.targetValues = targetValues;
trimSolution.finalResponse = finalResponse;
trimSolution.trimResidual = finalResidual;
trimSolution.residualTolerance = residualTolerance;
trimSolution.converged = converged;
trimSolution.statusMessage = statusMessage;
trimSolution.summary = struct( ...
    "targetChannels", targetChannels, ...
    "targetValues", targetValues, ...
    "finalResponse", finalResponse, ...
    "finalResidual", finalResidual, ...
    "converged", converged, ...
    "statusMessage", statusMessage);
if isfield(finalCaseResults, "loadHistory") && isfield(finalCaseResults.loadHistory, "referenceFrame")
    trimSolution.outputReferenceFrame = finalCaseResults.loadHistory.referenceFrame;
else
    trimSolution.outputReferenceFrame = "shaft_fixed_nonrotating_frame_S";
end
trimSolution.thrustDefinition = "thrust = -Fz_S";
end
