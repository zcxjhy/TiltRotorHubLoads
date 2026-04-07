function responseHistory = run_periodic_response(cfg, vehicleModel, operatingState)
%RUN_PERIODIC_RESPONSE Integrate blade modal states until periodic steady state.
% Inputs:
%   cfg [struct] Full analysis configuration.
%   vehicleModel [struct] Reduced-order vehicle model.
%   operatingState [struct] Derived operating quantities from compute_operating_state().
% Outputs:
%   responseHistory [struct] Periodic-response result container.
%       .time_s [1xNs] Stored final-revolution time history [s]
%       .azimuth_rad [1xNs] Stored final-revolution reference azimuth [rad]
%       .q_rad [Nstate x Ns] Generalized coordinates [rad-equivalent]
%       .qd_rad_s [Nstate x Ns] Generalized rates [rad/s]
%       .qdd_rad_s2 [Nstate x Ns] Generalized accelerations [rad/s^2]
%       .stateHistory [struct] Stable nested state-history struct
%       .bladeLoadsHistory [struct] Stable nested blade-load-history struct
%       .hubLoadsHistory [struct] Stable nested hub-load-history struct
%       .periodicInfo [struct] Periodic convergence and revolution metadata
%
% Notes:
%   This first-version solver uses semi-implicit Euler azimuth marching over
%   multiple revolutions. The final stored revolution is returned along with
%   periodic convergence metrics. The frozen azimuth convention is
%   psi(t) = psi0 + rotorDir * Omega * t.

azimuthStep_rad = deg2rad(cfg.solver.azimuthStep_deg);
nSamples = max(12, round(2.0 * pi / max(azimuthStep_rad, eps)));
rotorDir = vehicleModel.rotor.rotorDir;
azimuthGrid_rad = vehicleModel.rotor.referenceAzimuth_rad ...
    + rotorDir * (0:nSamples - 1) * (2.0 * pi / nSamples);
dt_s = (2.0 * pi / vehicleModel.rotor.angularSpeed_rad_s) / nSamples;

nStates = vehicleModel.bladeModal.nStates;
nModesPerBlade = vehicleModel.bladeModal.nModesPerBlade;
nBlades = vehicleModel.bladeModal.nBlades;
nStations = numel(vehicleModel.blade.geometry.radialStations_m);

M_kg_m2 = vehicleModel.bladeModal.M_kg_m2;
C_Nms_rad = vehicleModel.bladeModal.C_Nms_rad;
K_Nm_rad = vehicleModel.bladeModal.K_Nm_rad;

qCurrent_rad = cfg.solver.initialState.q0_rad(:);
qdCurrent_rad_s = cfg.solver.initialState.qd0_rad_s(:);

if numel(qCurrent_rad) ~= nStates || numel(qdCurrent_rad_s) ~= nStates
    error("Initial state size mismatch. Expected %d generalized coordinates.", nStates);
end

storedRevolution = local_preallocate_revolution(nStates, nModesPerBlade, nBlades, nStations, nSamples);
periodicResidualHistory = nan(cfg.solver.maxRevolutions, 1);
qResidualHistory = nan(cfg.solver.maxRevolutions, 1);
qdResidualHistory = nan(cfg.solver.maxRevolutions, 1);
converged = false;
globalTimeStart_s = 0.0;

for revolutionIndex = 1:cfg.solver.maxRevolutions
    qStart_rad = qCurrent_rad;
    qdStart_rad_s = qdCurrent_rad_s;

    for sampleIndex = 1:nSamples
        modalState.q_rad = qCurrent_rad;
        modalState.qd_rad_s = qdCurrent_rad_s;

        referenceAzimuth_rad = azimuthGrid_rad(sampleIndex);
        aeroLoads = compute_aero_loads(cfg, vehicleModel, operatingState, referenceAzimuth_rad, modalState);
        rootJointLoads = compute_root_joint_loads(vehicleModel, modalState);

        totalGeneralizedLoads_Nm = aeroLoads.generalizedLoadsVector_Nm + rootJointLoads.generalizedLoads_Nm(:);
        qddCurrent_rad_s2 = M_kg_m2 \ ...
            (totalGeneralizedLoads_Nm - C_Nms_rad * qdCurrent_rad_s - K_Nm_rad * qCurrent_rad);

        storedRevolution = local_store_sample(storedRevolution, sampleIndex, globalTimeStart_s + (sampleIndex - 1) * dt_s, ...
            referenceAzimuth_rad, qCurrent_rad, qdCurrent_rad_s, qddCurrent_rad_s2, aeroLoads, rootJointLoads);

        qdCurrent_rad_s = qdCurrent_rad_s + dt_s * qddCurrent_rad_s2;
        qCurrent_rad = qCurrent_rad + dt_s * qdCurrent_rad_s;
    end

    qResidual = norm(qCurrent_rad - qStart_rad) / max(norm(qStart_rad), 1.0);
    qdResidual = norm(qdCurrent_rad_s - qdStart_rad_s) / max(norm(qdStart_rad_s), 1.0);
    periodicResidual = max(qResidual, qdResidual);

    periodicResidualHistory(revolutionIndex) = periodicResidual;
    qResidualHistory(revolutionIndex) = qResidual;
    qdResidualHistory(revolutionIndex) = qdResidual;
    globalTimeStart_s = globalTimeStart_s + 2.0 * pi / vehicleModel.rotor.angularSpeed_rad_s;

    if revolutionIndex >= cfg.solver.minRevolutions && periodicResidual <= cfg.solver.periodicTolerance
        converged = true;
        break;
    end
end

hubLoadsHistory = extract_hub_loads(cfg, vehicleModel, operatingState, storedRevolution);
bladeLoadsHistory = local_build_blade_load_history(storedRevolution);
stateHistoryStruct = local_build_state_history(storedRevolution);
periodicInfo = local_build_periodic_info(cfg, vehicleModel, revolutionIndex, converged, periodicResidualHistory, qResidualHistory, qdResidualHistory, qCurrent_rad, qdCurrent_rad_s);

responseHistory.time_s = storedRevolution.time_s;
responseHistory.azimuth_rad = storedRevolution.azimuth_rad;
responseHistory.q_rad = storedRevolution.q_rad;
responseHistory.qd_rad_s = storedRevolution.qd_rad_s;
responseHistory.qdd_rad_s2 = storedRevolution.qdd_rad_s2;
responseHistory.bladeAzimuth_rad = storedRevolution.bladeAzimuth_rad;
responseHistory.bladeGeneralizedAeroLoads_Nm = storedRevolution.bladeGeneralizedAeroLoads_Nm;
responseHistory.bladeGeneralizedRootLoads_Nm = storedRevolution.bladeGeneralizedRootLoads_Nm;
responseHistory.bladeGeneralizedTotalLoads_Nm = storedRevolution.bladeGeneralizedTotalLoads_Nm;
responseHistory.hubAeroForcesShaft_N = storedRevolution.hubAeroForcesShaft_N;
responseHistory.hubAeroMomentsShaft_Nm = storedRevolution.hubAeroMomentsShaft_Nm;
responseHistory.rootRotations_rad = storedRevolution.rootRotations_rad;
responseHistory.rootRotationRates_rad_s = storedRevolution.rootRotationRates_rad_s;
responseHistory.rootStiffnessMoments_Nm = storedRevolution.rootStiffnessMoments_Nm;
responseHistory.rootDampingMoments_Nm = storedRevolution.rootDampingMoments_Nm;
responseHistory.rootElasticMoments_Nm = storedRevolution.rootElasticMoments_Nm;
responseHistory.sectionNormalForce_N = storedRevolution.sectionNormalForce_N;
responseHistory.sectionTangentialForce_N = storedRevolution.sectionTangentialForce_N;
responseHistory.sectionAeroMoment_Nm = storedRevolution.sectionAeroMoment_Nm;
responseHistory.sectionAngleOfAttack_rad = storedRevolution.sectionAngleOfAttack_rad;
responseHistory.sectionPitch_rad = storedRevolution.sectionPitch_rad;
responseHistory.sectionInflowAngle_rad = storedRevolution.sectionInflowAngle_rad;
responseHistory.sectionRelativeVelocity_mps = storedRevolution.sectionRelativeVelocity_mps;
responseHistory.stateHistory = stateHistoryStruct;
responseHistory.bladeLoadsHistory = bladeLoadsHistory;
responseHistory.hubLoadsHistory = hubLoadsHistory;
responseHistory.hubLoadHistory = hubLoadsHistory;
responseHistory.hubLoads_N_Nm = hubLoadsHistory.loads_N_Nm;
responseHistory.periodicInfo = periodicInfo;
responseHistory.initialState = periodicInfo.initialState;
responseHistory.finalState = periodicInfo.finalState;
responseHistory.integrationMethod = cfg.solver.integrationMethod;
responseHistory.numRevolutionsCompleted = periodicInfo.numRevolutionsCompleted;
responseHistory.periodicResidual = periodicInfo.periodicResidual;
responseHistory.periodicResidualHistory = periodicInfo.periodicResidualHistory;
responseHistory.converged = periodicInfo.converged;
responseHistory.axisOrder = {"Fx", "Fy", "Fz", "Mx", "My", "Mz"};
end

function storedRevolution = local_preallocate_revolution(nStates, nModesPerBlade, nBlades, nStations, nSamples)
%LOCAL_PREALLOCATE_REVOLUTION Allocate stored final-revolution arrays.

storedRevolution.time_s = zeros(1, nSamples);
storedRevolution.azimuth_rad = zeros(1, nSamples);
storedRevolution.bladeAzimuth_rad = zeros(nBlades, nSamples);
storedRevolution.q_rad = zeros(nStates, nSamples);
storedRevolution.qd_rad_s = zeros(nStates, nSamples);
storedRevolution.qdd_rad_s2 = zeros(nStates, nSamples);
storedRevolution.bladeGeneralizedAeroLoads_Nm = zeros(nModesPerBlade, nBlades, nSamples);
storedRevolution.bladeGeneralizedRootLoads_Nm = zeros(nModesPerBlade, nBlades, nSamples);
storedRevolution.bladeGeneralizedTotalLoads_Nm = zeros(nModesPerBlade, nBlades, nSamples);
storedRevolution.hubAeroForcesShaft_N = zeros(3, nSamples);
storedRevolution.hubAeroMomentsShaft_Nm = zeros(3, nSamples);
storedRevolution.rootRotations_rad = zeros(3, nBlades, nSamples);
storedRevolution.rootRotationRates_rad_s = zeros(3, nBlades, nSamples);
storedRevolution.rootStiffnessMoments_Nm = zeros(3, nBlades, nSamples);
storedRevolution.rootDampingMoments_Nm = zeros(3, nBlades, nSamples);
storedRevolution.rootElasticMoments_Nm = zeros(3, nBlades, nSamples);
storedRevolution.sectionNormalForce_N = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionTangentialForce_N = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionAeroMoment_Nm = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionAngleOfAttack_rad = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionPitch_rad = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionInflowAngle_rad = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionRelativeVelocity_mps = zeros(nStations, nBlades, nSamples);
storedRevolution.sectionForceVectorsShaft_N = zeros(3, nStations, nBlades, nSamples);
storedRevolution.sectionMomentVectorsShaft_Nm = zeros(3, nStations, nBlades, nSamples);
storedRevolution.sectionPositionVectorsShaft_m = zeros(3, nStations, nBlades, nSamples);
end

function storedRevolution = local_store_sample(storedRevolution, sampleIndex, time_s, azimuth_rad, ...
    q_rad, qd_rad_s, qdd_rad_s2, aeroLoads, rootJointLoads)
%LOCAL_STORE_SAMPLE Store one azimuth step in the final-revolution history.

storedRevolution.time_s(sampleIndex) = time_s;
storedRevolution.azimuth_rad(sampleIndex) = azimuth_rad;
storedRevolution.bladeAzimuth_rad(:, sampleIndex) = aeroLoads.bladeAzimuth_rad(:);
storedRevolution.q_rad(:, sampleIndex) = q_rad;
storedRevolution.qd_rad_s(:, sampleIndex) = qd_rad_s;
storedRevolution.qdd_rad_s2(:, sampleIndex) = qdd_rad_s2;
storedRevolution.bladeGeneralizedAeroLoads_Nm(:, :, sampleIndex) = aeroLoads.generalizedLoadsPerBlade_Nm;
storedRevolution.bladeGeneralizedRootLoads_Nm(:, :, sampleIndex) = rootJointLoads.generalizedLoads_Nm;
storedRevolution.bladeGeneralizedTotalLoads_Nm(:, :, sampleIndex) = ...
    aeroLoads.generalizedLoadsPerBlade_Nm + rootJointLoads.generalizedLoads_Nm;
storedRevolution.hubAeroForcesShaft_N(:, sampleIndex) = aeroLoads.hubAeroForcesShaft_N;
storedRevolution.hubAeroMomentsShaft_Nm(:, sampleIndex) = aeroLoads.hubAeroMomentsShaft_Nm;
storedRevolution.rootRotations_rad(:, :, sampleIndex) = rootJointLoads.rotations_rad;
storedRevolution.rootRotationRates_rad_s(:, :, sampleIndex) = rootJointLoads.rotationRates_rad_s;
storedRevolution.rootStiffnessMoments_Nm(:, :, sampleIndex) = rootJointLoads.stiffnessMoments_Nm;
storedRevolution.rootDampingMoments_Nm(:, :, sampleIndex) = rootJointLoads.dampingMoments_Nm;
storedRevolution.rootElasticMoments_Nm(:, :, sampleIndex) = rootJointLoads.elasticMoments_Nm;
storedRevolution.sectionNormalForce_N(:, :, sampleIndex) = aeroLoads.sectionNormalForce_N;
storedRevolution.sectionTangentialForce_N(:, :, sampleIndex) = aeroLoads.sectionTangentialForce_N;
storedRevolution.sectionAeroMoment_Nm(:, :, sampleIndex) = aeroLoads.sectionAeroMoment_Nm;
storedRevolution.sectionAngleOfAttack_rad(:, :, sampleIndex) = aeroLoads.sectionAngleOfAttack_rad;
storedRevolution.sectionPitch_rad(:, :, sampleIndex) = aeroLoads.sectionPitch_rad;
storedRevolution.sectionInflowAngle_rad(:, :, sampleIndex) = aeroLoads.sectionInflowAngle_rad;
storedRevolution.sectionRelativeVelocity_mps(:, :, sampleIndex) = aeroLoads.sectionRelativeVelocity_mps;
storedRevolution.sectionForceVectorsShaft_N(:, :, :, sampleIndex) = aeroLoads.sectionForceVectorsShaft_N;
storedRevolution.sectionMomentVectorsShaft_Nm(:, :, :, sampleIndex) = aeroLoads.sectionMomentVectorsShaft_Nm;
storedRevolution.sectionPositionVectorsShaft_m(:, :, :, sampleIndex) = aeroLoads.sectionPositionVectorsShaft_m;
end

function stateHistoryStruct = local_build_state_history(storedRevolution)
%LOCAL_BUILD_STATE_HISTORY Build the nested state history struct.

stateHistoryStruct.time_s = storedRevolution.time_s;
stateHistoryStruct.azimuth_rad = storedRevolution.azimuth_rad;
stateHistoryStruct.q_rad = storedRevolution.q_rad;
stateHistoryStruct.qd_rad_s = storedRevolution.qd_rad_s;
stateHistoryStruct.qdd_rad_s2 = storedRevolution.qdd_rad_s2;
stateHistoryStruct.bladeAzimuth_rad = storedRevolution.bladeAzimuth_rad;
end

function bladeLoadsHistory = local_build_blade_load_history(storedRevolution)
%LOCAL_BUILD_BLADE_LOAD_HISTORY Build the nested blade loads struct.

bladeLoadsHistory.bladeAzimuth_rad = storedRevolution.bladeAzimuth_rad;
bladeLoadsHistory.generalizedAeroLoads_Nm = storedRevolution.bladeGeneralizedAeroLoads_Nm;
bladeLoadsHistory.generalizedRootLoads_Nm = storedRevolution.bladeGeneralizedRootLoads_Nm;
bladeLoadsHistory.generalizedTotalLoads_Nm = storedRevolution.bladeGeneralizedTotalLoads_Nm;
bladeLoadsHistory.sectionNormalForce_N = storedRevolution.sectionNormalForce_N;
bladeLoadsHistory.sectionTangentialForce_N = storedRevolution.sectionTangentialForce_N;
bladeLoadsHistory.sectionAeroMoment_Nm = storedRevolution.sectionAeroMoment_Nm;
bladeLoadsHistory.sectionAngleOfAttack_rad = storedRevolution.sectionAngleOfAttack_rad;
bladeLoadsHistory.sectionPitch_rad = storedRevolution.sectionPitch_rad;
bladeLoadsHistory.sectionInflowAngle_rad = storedRevolution.sectionInflowAngle_rad;
bladeLoadsHistory.sectionRelativeVelocity_mps = storedRevolution.sectionRelativeVelocity_mps;
bladeLoadsHistory.sectionForceVectorsShaft_N = storedRevolution.sectionForceVectorsShaft_N;
bladeLoadsHistory.sectionMomentVectorsShaft_Nm = storedRevolution.sectionMomentVectorsShaft_Nm;
bladeLoadsHistory.sectionPositionVectorsShaft_m = storedRevolution.sectionPositionVectorsShaft_m;
bladeLoadsHistory.rootRotations_rad = storedRevolution.rootRotations_rad;
bladeLoadsHistory.rootStiffnessMoments_Nm = storedRevolution.rootStiffnessMoments_Nm;
bladeLoadsHistory.rootDampingMoments_Nm = storedRevolution.rootDampingMoments_Nm;
bladeLoadsHistory.rootElasticMoments_Nm = storedRevolution.rootElasticMoments_Nm;
end

function periodicInfo = local_build_periodic_info(cfg, vehicleModel, revolutionIndex, converged, periodicResidualHistory, ...
    qResidualHistory, qdResidualHistory, qFinal_rad, qdFinal_rad_s)
%LOCAL_BUILD_PERIODIC_INFO Build periodic convergence metadata.

periodicInfo.integrationMethod = cfg.solver.integrationMethod;
periodicInfo.minRevolutions = cfg.solver.minRevolutions;
periodicInfo.maxRevolutions = cfg.solver.maxRevolutions;
periodicInfo.convergenceTolerance = cfg.solver.periodicTolerance;
periodicInfo.psiTimeLaw = "psi(t) = psi0 + rotorDir * Omega * t";
periodicInfo.rotorDir = vehicleModel.rotor.rotorDir;
periodicInfo.referenceAzimuth_rad = vehicleModel.rotor.referenceAzimuth_rad;
periodicInfo.azimuthStep_deg = cfg.solver.azimuthStep_deg;
periodicInfo.numRevolutionsCompleted = revolutionIndex;
periodicInfo.converged = converged;
periodicInfo.periodicResidual = periodicResidualHistory(revolutionIndex);
periodicInfo.qResidual = qResidualHistory(revolutionIndex);
periodicInfo.qdResidual = qdResidualHistory(revolutionIndex);
periodicInfo.periodicResidualHistory = periodicResidualHistory(1:revolutionIndex);
periodicInfo.qResidualHistory = qResidualHistory(1:revolutionIndex);
periodicInfo.qdResidualHistory = qdResidualHistory(1:revolutionIndex);
periodicInfo.initialState.q0_rad = cfg.solver.initialState.q0_rad(:);
periodicInfo.initialState.qd0_rad_s = cfg.solver.initialState.qd0_rad_s(:);
periodicInfo.finalState.q_rad = qFinal_rad;
periodicInfo.finalState.qd_rad_s = qdFinal_rad_s;
end
