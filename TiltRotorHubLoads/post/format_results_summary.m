function [summaryText, summaryStruct] = format_results_summary(cfg, harmonics, context)
%FORMAT_RESULTS_SUMMARY Format a readable case summary and a stable summary struct.
% Inputs:
%   cfg [struct] Full analysis configuration.
%   harmonics [struct] Harmonic decomposition output from compute_harmonics().
%   context [struct] Optional context with fields such as:
%       .operatingState [struct]
%       .trim [struct]
% Outputs:
%   summaryText [char] Multi-line summary string.
%   summaryStruct [struct] Stable summary data for downstream use.

if nargin < 3 || isempty(context)
    context = struct();
end

orders = harmonics.orders;
componentOrder = string(harmonics.componentOrder);
meanLoads = harmonics.meanValues;
harmonicAmplitudes = harmonics.amplitudes;

summaryStruct.case.name = cfg.case.name;
summaryStruct.case.regime = cfg.case.regime;
summaryStruct.case.description = cfg.case.description;
summaryStruct.flight.trueAirspeed_mps = cfg.flight.trueAirspeed_mps;
summaryStruct.flight.rotorTilt_deg = cfg.flight.rotorTilt_deg;
summaryStruct.flight.density_kg_m3 = cfg.flight.density_kg_m3;
summaryStruct.controls.collective_deg = cfg.controls.collective_deg;
summaryStruct.controls.lateralCyclic_deg = cfg.controls.lateralCyclic_deg;
summaryStruct.controls.longitudinalCyclic_deg = cfg.controls.longitudinalCyclic_deg;
summaryStruct.outputReferenceFrame = cfg.loads.referenceFrame;
summaryStruct.outputReferenceFrameDescription = ...
    "Final default hub loads are reported in shaft-fixed non-rotating frame S.";
summaryStruct.conventions.psi = cfg.rotor.psiConvention;
summaryStruct.conventions.psiTimeLaw = cfg.rotor.psiTimeLaw;
summaryStruct.conventions.rotorDir = cfg.rotor.rotorDir;
summaryStruct.conventions.pitchLaw = cfg.controls.pitchConvention;
summaryStruct.conventions.thrustDefinition = cfg.loads.thrustDefinition;
summaryStruct.loads.componentOrder = componentOrder;
summaryStruct.loads.meanValues = meanLoads;
summaryStruct.loads.thrust_N = -meanLoads(3);
summaryStruct.harmonics.orders = orders;
summaryStruct.harmonics.amplitudes = harmonicAmplitudes;
summaryStruct.harmonics.method = harmonics.method;
summaryStruct.harmonics.phaseConvention = harmonics.phaseConvention;

summaryStruct.loads.byComponent = struct();
summaryStruct.harmonics.byComponent = struct();
for componentIndex = 1:numel(componentOrder)
    label = char(componentOrder(componentIndex));
    summaryStruct.loads.byComponent.(label) = meanLoads(componentIndex);
    summaryStruct.harmonics.byComponent.(label).orders = orders;
    summaryStruct.harmonics.byComponent.(label).mean = meanLoads(componentIndex);
    summaryStruct.harmonics.byComponent.(label).amplitudes = harmonicAmplitudes(componentIndex, :);
end

if isfield(context, "operatingState")
    summaryStruct.flight.resolvedRegime = context.operatingState.regime;
    summaryStruct.flight.advanceRatio = context.operatingState.advanceRatio;
    summaryStruct.flight.inflowRatio = context.operatingState.inflowRatio;
end

if isfield(context, "loadHistory")
    summaryStruct.outputReferenceFrame = context.loadHistory.referenceFrame;
    summaryStruct.loads.thrustHistory_N = context.loadHistory.thrust_N;
    summaryStruct.loads.meanThrust_N = context.loadHistory.meanThrust_N;
else
    summaryStruct.loads.meanThrust_N = -meanLoads(3);
end

if isfield(context, "trim")
    summaryStruct.trim.enabled = true;
    summaryStruct.trim.converged = context.trim.converged;
    summaryStruct.trim.statusMessage = context.trim.statusMessage;
    summaryStruct.trim.targetChannels = context.trim.targetChannels;
    summaryStruct.trim.targetValues = context.trim.targetValues;
    summaryStruct.trim.finalResponse = context.trim.finalResponse;
    summaryStruct.trim.finalResidual = context.trim.trimResidual;
else
    summaryStruct.trim.enabled = cfg.trim.enable;
    summaryStruct.trim.converged = false;
    summaryStruct.trim.statusMessage = "No trim result attached.";
    summaryStruct.trim.targetChannels = string.empty(0, 1);
    summaryStruct.trim.targetValues = [];
    summaryStruct.trim.finalResponse = [];
    summaryStruct.trim.finalResidual = [];
end

lines = {
    sprintf("Case: %s [%s]", cfg.case.name, cfg.case.regime)
    sprintf("Flight: V=%.3f m/s, tilt=%.3f deg, rho=%.4f kg/m^3", ...
        cfg.flight.trueAirspeed_mps, cfg.flight.rotorTilt_deg, cfg.flight.density_kg_m3)
    sprintf("Controls [deg]: collective=%.3f, lateral=%.3f, longitudinal=%.3f", ...
        cfg.controls.collective_deg, cfg.controls.lateralCyclic_deg, cfg.controls.longitudinalCyclic_deg)
    sprintf("Output frame: %s", summaryStruct.outputReferenceFrame)
    sprintf("Thrust definition: %s", cfg.loads.thrustDefinition)
    };

if isfield(context, "trim")
    lines{end + 1} = sprintf("Trim: converged=%d, residual norm=%.3f", ...
        context.trim.converged, norm(context.trim.trimResidual));
    for targetIndex = 1:numel(context.trim.targetChannels)
        lines{end + 1} = sprintf("  %s: response=%.3f, target=%.3f, residual=%.3f", ...
            char(context.trim.targetChannels(targetIndex)), ...
            context.trim.finalResponse(targetIndex), ...
            context.trim.targetValues(targetIndex), ...
            context.trim.trimResidual(targetIndex));
    end
end

lines{end + 1} = sprintf(['Mean loads: Fx=%.3f N, Fy=%.3f N, Fz=%.3f N, ' ...
    'Mx=%.3f N*m, My=%.3f N*m, Mz=%.3f N*m'], ...
    meanLoads(1), meanLoads(2), meanLoads(3), meanLoads(4), meanLoads(5), meanLoads(6));
lines{end + 1} = sprintf("Mean thrust: %.3f N", -meanLoads(3));

for orderIndex = 1:numel(orders)
    if orders(orderIndex) == 0
        continue;
    end

    amplitudeParts = cell(numel(componentOrder), 1);
    for componentIndex = 1:numel(componentOrder)
        unitLabel = "N";
        if componentIndex >= 4
            unitLabel = "N*m";
        end
        amplitudeParts{componentIndex} = sprintf("%s=%.3f %s", ...
            char(componentOrder(componentIndex)), harmonicAmplitudes(componentIndex, orderIndex), char(unitLabel));
    end
    amplitudeText = amplitudeParts{1};
    for componentIndex = 2:numel(componentOrder)
        amplitudeText = [amplitudeText, ', ', amplitudeParts{componentIndex}]; %#ok<AGROW>
    end
    lines{end + 1} = [num2str(double(orders(orderIndex))), 'P amplitudes: ', amplitudeText];
end

summaryText = '';
for lineIndex = 1:numel(lines)
    lineText = char(lines{lineIndex});
    if lineIndex == 1
        summaryText = lineText;
    else
        summaryText = sprintf('%s\n%s', summaryText, lineText);
    end
end
summaryStruct.text = summaryText;
end
