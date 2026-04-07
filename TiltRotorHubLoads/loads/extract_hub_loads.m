function loadHistory = extract_hub_loads(cfg, vehicleModel, operatingState, stateHistory)
%EXTRACT_HUB_LOADS Assemble six-component hub loads in the shaft-fixed frame.
% Inputs:
%   cfg [struct] Full analysis configuration.
%   vehicleModel [struct] Reduced-order vehicle model.
%   operatingState [struct] Derived operating quantities from compute_operating_state().
%   stateHistory [struct] Final-revolution history from run_periodic_response().
% Outputs:
%   loadHistory [struct] Hub-load history.
%       .loads_N_Nm [6xNs] Six-component loads in the fixed order
%           [Fx; Fy; Fz; Mx; My; Mz]
%       .referenceFrame [char] Output frame label
%       .referenceFrameFamily [char] "shaft_fixed_nonrotating"
%       .thrust_N [1xNs] Engineering thrust defined as -Fz_S [N]
%       .bladeContributionShaft_N_Nm [6xNb x Ns] Per-blade contribution in S
%
% Notes:
%   - the default final output is the shaft-fixed non-rotating frame S
%   - hub rotating frame H is retained only for debug and compatibility
%   - thrust is reported as thrust = -Fz_S
%   - the current implementation assumes a single-rotor reduced-order load path

nSamples = numel(stateHistory.azimuth_rad);
nBlades = vehicleModel.bladeModal.nBlades;
nStations = size(stateHistory.sectionForceVectorsShaft_N, 2);

loadsShaft_N_Nm = zeros(6, nSamples);
loadsHubRotating_N_Nm = zeros(6, nSamples);
forcesShaft_N = zeros(3, nSamples);
momentsShaft_Nm = zeros(3, nSamples);
forcesHub_N = zeros(3, nSamples);
momentsHub_Nm = zeros(3, nSamples);
aeroLoadsShaft_N_Nm = zeros(6, nSamples);
rootLoadsShaft_N_Nm = zeros(6, nSamples);
rootMomentVectorsShaft_Nm = zeros(3, nBlades, nSamples);
bladeContributionShaft_N_Nm = zeros(6, nBlades, nSamples);
bladeContributionHub_N_Nm = zeros(6, nBlades, nSamples);
rotationHubFromShaft = zeros(3, 3, nSamples);

for sampleIndex = 1:nSamples
    referenceAzimuth_rad = stateHistory.azimuth_rad(sampleIndex);
    R_HS = local_rotz(-referenceAzimuth_rad);
    rotationHubFromShaft(:, :, sampleIndex) = R_HS;

    totalForceShaft_N = zeros(3, 1);
    totalMomentShaft_Nm = zeros(3, 1);
    totalRootMomentShaft_Nm = zeros(3, 1);

    for bladeIndex = 1:nBlades
        bladeForceShaft_N = zeros(3, 1);
        bladeMomentShaft_Nm = zeros(3, 1);

        for stationIndex = 1:nStations
            sectionForceShaft_N = stateHistory.sectionForceVectorsShaft_N(:, stationIndex, bladeIndex, sampleIndex);
            sectionMomentShaft_Nm = stateHistory.sectionMomentVectorsShaft_Nm(:, stationIndex, bladeIndex, sampleIndex);
            sectionPositionShaft_m = stateHistory.sectionPositionVectorsShaft_m(:, stationIndex, bladeIndex, sampleIndex);

            bladeForceShaft_N = bladeForceShaft_N + sectionForceShaft_N;
            bladeMomentShaft_Nm = bladeMomentShaft_Nm ...
                + cross(sectionPositionShaft_m, sectionForceShaft_N) ...
                + sectionMomentShaft_Nm;
        end

        bladeAzimuth_rad = stateHistory.bladeAzimuth_rad(bladeIndex, sampleIndex);
        e_r = [cos(bladeAzimuth_rad); sin(bladeAzimuth_rad); 0.0];
        e_psi = [-sin(bladeAzimuth_rad); cos(bladeAzimuth_rad); 0.0];
        e_z = [0.0; 0.0; 1.0];

        rootMomentComponents_Nm = stateHistory.rootElasticMoments_Nm(:, bladeIndex, sampleIndex);
        rootMomentVectorShaft_Nm = ...
            rootMomentComponents_Nm(1) * e_psi ...
            + rootMomentComponents_Nm(2) * e_z ...
            + rootMomentComponents_Nm(3) * e_r;

        bladeTotalMomentShaft_Nm = bladeMomentShaft_Nm + rootMomentVectorShaft_Nm;

        rootMomentVectorsShaft_Nm(:, bladeIndex, sampleIndex) = rootMomentVectorShaft_Nm;
        bladeContributionShaft_N_Nm(:, bladeIndex, sampleIndex) = [bladeForceShaft_N; bladeTotalMomentShaft_Nm];
        bladeContributionHub_N_Nm(:, bladeIndex, sampleIndex) = [R_HS * bladeForceShaft_N; R_HS * bladeTotalMomentShaft_Nm];

        totalForceShaft_N = totalForceShaft_N + bladeForceShaft_N;
        totalMomentShaft_Nm = totalMomentShaft_Nm + bladeMomentShaft_Nm;
        totalRootMomentShaft_Nm = totalRootMomentShaft_Nm + rootMomentVectorShaft_Nm;
    end

    totalForceHub_N = R_HS * totalForceShaft_N;
    totalMomentHub_Nm = R_HS * (totalMomentShaft_Nm + totalRootMomentShaft_Nm);

    loadsShaft_N_Nm(:, sampleIndex) = [totalForceShaft_N; totalMomentShaft_Nm + totalRootMomentShaft_Nm];
    loadsHubRotating_N_Nm(:, sampleIndex) = [totalForceHub_N; totalMomentHub_Nm];
    forcesShaft_N(:, sampleIndex) = totalForceShaft_N;
    momentsShaft_Nm(:, sampleIndex) = totalMomentShaft_Nm + totalRootMomentShaft_Nm;
    forcesHub_N(:, sampleIndex) = totalForceHub_N;
    momentsHub_Nm(:, sampleIndex) = totalMomentHub_Nm;
    aeroLoadsShaft_N_Nm(:, sampleIndex) = [totalForceShaft_N; totalMomentShaft_Nm];
    rootLoadsShaft_N_Nm(:, sampleIndex) = [zeros(3, 1); totalRootMomentShaft_Nm];
end

loadHistory.time_s = stateHistory.time_s;
loadHistory.azimuth_rad = stateHistory.azimuth_rad;
loadHistory.loads_N_Nm = loadsShaft_N_Nm;
loadHistory.forces_N = forcesShaft_N;
loadHistory.moments_Nm = momentsShaft_Nm;
loadHistory.meanLoads_N_Nm = mean(loadsShaft_N_Nm, 2);
loadHistory.thrust_N = -loadsShaft_N_Nm(3, :);
loadHistory.meanThrust_N = -mean(loadsShaft_N_Nm(3, :), 2);
loadHistory.componentOrder = cfg.loads.componentOrder;
loadHistory.referenceFrame = cfg.loads.referenceFrame;
loadHistory.referenceFrameFamily = "shaft_fixed_nonrotating";
loadHistory.referenceFrameDescription = ...
    "Final default load output is in shaft-fixed non-rotating frame S. +z_S points downstream. Engineering thrust is thrust = -Fz_S.";
loadHistory.singleRotorReducedOrderAssumption = true;
loadHistory.aeroLoadsShaftFrame_N_Nm = aeroLoadsShaft_N_Nm;
loadHistory.rootLoadsShaftFrame_N_Nm = rootLoadsShaft_N_Nm;
loadHistory.rootMomentVectorsShaft_Nm = rootMomentVectorsShaft_Nm;
loadHistory.bladeContributionShaft_N_Nm = bladeContributionShaft_N_Nm;
loadHistory.bladeContributionHub_N_Nm = bladeContributionHub_N_Nm;
loadHistory.rotationHubFromShaft = rotationHubFromShaft;
loadHistory.loadsHubRotating_N_Nm = loadsHubRotating_N_Nm;
loadHistory.forcesHubRotating_N = forcesHub_N;
loadHistory.momentsHubRotating_Nm = momentsHub_Nm;
loadHistory.debugHubFrame.referenceFrame = cfg.loads.compatibilityDebugFrame;
loadHistory.debugHubFrame.loads_N_Nm = loadsHubRotating_N_Nm;
loadHistory.debugHubFrame.forces_N = forcesHub_N;
loadHistory.debugHubFrame.moments_Nm = momentsHub_Nm;
loadHistory.transformInterface.bodyFrame = cfg.loads.bodyFrameInterface;
loadHistory.transformInterface.status = ...
    "TODO: implement S-frame to body-frame transformation using operatingState.transforms.R_BS once body-frame outputs are required.";
loadHistory.operatingRegime = operatingState.regime;
loadHistory.notes = [
    "Hub loads are assembled from sectional aerodynamic forces and root elastic-bearing moments."
    "The present implementation is a single-rotor reduced-order framework and does not yet include wing/body interference loads."
    "Final default loads are reported in frame S. Hub rotating frame H is retained only as a debug/compatibility output."
    ];
end

function Rz = local_rotz(angle_rad)
%LOCAL_ROTZ Rotation about +z. Units: angle_rad in [rad].

Rz = [
    cos(angle_rad), -sin(angle_rad), 0.0
    sin(angle_rad), cos(angle_rad), 0.0
    0.0, 0.0, 1.0
    ];
end
