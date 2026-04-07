function aeroLoads = compute_aero_loads(cfg, vehicleModel, operatingState, azimuth_rad, modalState)
%COMPUTE_AERO_LOADS Compute first-version quasi-steady blade-element loads.
% Inputs:
%   cfg [struct] Full analysis configuration.
%   vehicleModel [struct] Reduced-order vehicle model.
%   operatingState [struct] Derived operating quantities from compute_operating_state().
%   azimuth_rad [scalar] Reference azimuth of blade 1 in shaft frame S [rad].
%   modalState [struct] Current modal state.
%       .q_rad [vector or matrix] Generalized coordinates [rad-equivalent]
%       .qd_rad_s [vector or matrix] Generalized rates [rad/s]
% Outputs:
%   aeroLoads [struct] Sectional and generalized aerodynamic loads.
%       .sectionNormalForce_N [Ns x Nb] Section normal forces [N]
%       .sectionTangentialForce_N [Ns x Nb] Section tangential forces [N]
%       .sectionAeroMoment_Nm [Ns x Nb] Section aerodynamic moments [N*m]
%       .generalizedLoadsPerBlade_Nm [Nm x Nb] Generalized aerodynamic loads [N*m]
%
% Modeling assumptions:
%   - quasi-steady blade-element aerodynamics
%   - linear lift model with clipping
%   - quadratic drag polar
%   - uniform induced velocity placeholder
%   - psi is a geometric azimuth only; physical rotation direction is
%     applied separately through rotorDir
%   - future BEMT and dynamic-inflow interfaces are reserved in aeroLoads.interfaces

nModesPerBlade = vehicleModel.bladeModal.nModesPerBlade;
nBlades = vehicleModel.bladeModal.nBlades;
nStations = numel(vehicleModel.blade.geometry.radialStations_m);

qByBlade_rad = local_reshape_state(modalState.q_rad, nModesPerBlade, nBlades);
qdByBlade_rad_s = local_reshape_state(modalState.qd_rad_s, nModesPerBlade, nBlades);

radialStations_m = vehicleModel.blade.geometry.radialStations_m(:);
elementWidths_m = vehicleModel.blade.geometry.elementWidths_m(:);
chord_m = vehicleModel.blade.geometry.chord_m(:);
twist_rad = deg2rad(vehicleModel.blade.geometry.twist_deg(:));
pitchAxisOffset_c = vehicleModel.blade.geometry.pitchAxisOffset_c(:);

flapShape_m_per_rad = vehicleModel.bladeModal.perBlade.sectionKinematics.flapShape_m_per_rad;
lagShape_m_per_rad = vehicleModel.bladeModal.perBlade.sectionKinematics.lagShape_m_per_rad;
torsionShape_rad_per_rad = vehicleModel.bladeModal.perBlade.sectionKinematics.torsionShape_rad_per_rad;
modeFamilies = string({vehicleModel.bladeModal.perBlade.generalizedCoordinateDefinition.family});

omega_rad_s = vehicleModel.rotor.angularSpeed_rad_s;
rotorDir = operatingState.kinematicConventions.rotorDir;
airVelocityShaft_mps = operatingState.airVelocityShaft_mps(:);
rho_kg_m3 = cfg.flight.density_kg_m3;
collective_rad = deg2rad(cfg.controls.collective_deg);
lateralCyclic_rad = deg2rad(cfg.controls.lateralCyclic_deg);
longitudinalCyclic_rad = deg2rad(cfg.controls.longitudinalCyclic_deg);

sectionNormalForce_N = zeros(nStations, nBlades);
sectionTangentialForce_N = zeros(nStations, nBlades);
sectionAeroMoment_Nm = zeros(nStations, nBlades);
sectionLift_N = zeros(nStations, nBlades);
sectionDrag_N = zeros(nStations, nBlades);
sectionDynamicPressure_Pa = zeros(nStations, nBlades);
sectionAngleOfAttack_rad = zeros(nStations, nBlades);
sectionPitch_rad = zeros(nStations, nBlades);
sectionTwist_rad = repmat(twist_rad, 1, nBlades);
sectionControlPitch_rad = zeros(nStations, nBlades);
sectionInflowAngle_rad = zeros(nStations, nBlades);
sectionTangentialVelocity_mps = zeros(nStations, nBlades);
sectionAxialVelocity_mps = zeros(nStations, nBlades);
sectionRelativeVelocity_mps = zeros(nStations, nBlades);
sectionLiftCoefficient = zeros(nStations, nBlades);
sectionDragCoefficient = zeros(nStations, nBlades);
sectionMomentCoefficient = zeros(nStations, nBlades);
sectionForceVectorsShaft_N = zeros(3, nStations, nBlades);
sectionMomentVectorsShaft_Nm = zeros(3, nStations, nBlades);
sectionPositionVectorsShaft_m = zeros(3, nStations, nBlades);
sectionRelativeVelocityVectorsShaft_mps = zeros(3, nStations, nBlades);
sectionInputs = repmat(struct( ...
    "relativeVelocityVectorShaft_mps", zeros(3, nStations), ...
    "relativeSpeed_mps", zeros(nStations, 1), ...
    "inflowAngle_rad", zeros(nStations, 1), ...
    "azimuth_rad", 0.0, ...
    "rotorDir", rotorDir, ...
    "localPitch_rad", zeros(nStations, 1), ...
    "localTwist_rad", zeros(nStations, 1), ...
    "controlPitch_rad", zeros(nStations, 1), ...
    "airDensity_kg_m3", rho_kg_m3 * ones(nStations, 1), ...
    "chord_m", chord_m, ...
    "elementWidth_m", elementWidths_m), nBlades, 1);
generalizedLoadsPerBlade_Nm = zeros(nModesPerBlade, nBlades);
hubAeroForcesShaft_N = zeros(3, 1);
hubAeroMomentsShaft_Nm = zeros(3, 1);
bladeAzimuth_rad = azimuth_rad + vehicleModel.rotor.bladeAzimuthOffsets_rad;

for bladeIndex = 1:nBlades
    psi_rad = bladeAzimuth_rad(bladeIndex);
    e_r = [cos(psi_rad); sin(psi_rad); 0.0];
    e_psi = [-sin(psi_rad); cos(psi_rad); 0.0];
    e_z = [0.0; 0.0; 1.0];

    qBlade_rad = qByBlade_rad(:, bladeIndex);
    qdBlade_rad_s = qdByBlade_rad_s(:, bladeIndex);

    flapDisplacement_m = flapShape_m_per_rad * qBlade_rad;
    lagDisplacement_m = lagShape_m_per_rad * qBlade_rad;
    torsion_rad = torsionShape_rad_per_rad * qBlade_rad;
    flapVelocity_mps = flapShape_m_per_rad * qdBlade_rad_s;
    lagVelocity_mps = lagShape_m_per_rad * qdBlade_rad_s;

    controlPitch_rad = collective_rad + longitudinalCyclic_rad * cos(psi_rad) + lateralCyclic_rad * sin(psi_rad);
    localPitch_rad = controlPitch_rad + twist_rad + torsion_rad;

    sectionInputs(bladeIndex).azimuth_rad = psi_rad;
    sectionInputs(bladeIndex).localPitch_rad = localPitch_rad;
    sectionInputs(bladeIndex).localTwist_rad = twist_rad;
    sectionInputs(bladeIndex).controlPitch_rad = controlPitch_rad * ones(nStations, 1);

    for stationIndex = 1:nStations
        radius_m = radialStations_m(stationIndex);
        chordStation_m = chord_m(stationIndex);
        dr_m = elementWidths_m(stationIndex);

        tangentialVelocity_mps = rotorDir * omega_rad_s * radius_m ...
            + lagVelocity_mps(stationIndex) ...
            - dot(airVelocityShaft_mps, e_psi);
        axialVelocity_mps = airVelocityShaft_mps(3) + flapVelocity_mps(stationIndex);
        relativeVelocityVectorShaft_mps = tangentialVelocity_mps * e_psi - axialVelocity_mps * e_z;
        relativeSpeed_mps = max(norm(relativeVelocityVectorShaft_mps), 1.0e-6);
        inflowAngle_rad = atan2(axialVelocity_mps, max(abs(tangentialVelocity_mps), 1.0e-9));
        angleOfAttack_rad = localPitch_rad(stationIndex) - inflowAngle_rad;

        [cl, cd, cm] = local_airfoil_placeholder(cfg, angleOfAttack_rad);
        dynamicPressureSection_Pa = 0.5 * rho_kg_m3 * relativeSpeed_mps ^ 2;
        dLift_N = dynamicPressureSection_Pa * chordStation_m * cl * dr_m;
        dDrag_N = dynamicPressureSection_Pa * chordStation_m * cd * dr_m;

        dNormal_N = dLift_N * cos(inflowAngle_rad) - dDrag_N * sin(inflowAngle_rad);
        dTangential_N = dDrag_N * cos(inflowAngle_rad) + dLift_N * sin(inflowAngle_rad);
        dPitchMoment_Nm = ...
            dynamicPressureSection_Pa * chordStation_m ^ 2 * cm * dr_m ...
            + dNormal_N * chordStation_m * pitchAxisOffset_c(stationIndex);

        tangentialDirectionSign = sign(tangentialVelocity_mps);
        if tangentialDirectionSign == 0.0
            tangentialDirectionSign = 1.0;
        end

        sectionForceVectorShaft_N = -tangentialDirectionSign * dTangential_N * e_psi - dNormal_N * e_z;
        sectionPositionVectorShaft_m = ...
            radius_m * e_r ...
            + lagDisplacement_m(stationIndex) * e_psi ...
            - flapDisplacement_m(stationIndex) * e_z;
        sectionPitchMomentVectorShaft_Nm = dPitchMoment_Nm * e_r;

        sectionNormalForce_N(stationIndex, bladeIndex) = dNormal_N;
        sectionTangentialForce_N(stationIndex, bladeIndex) = dTangential_N;
        sectionAeroMoment_Nm(stationIndex, bladeIndex) = dPitchMoment_Nm;
        sectionLift_N(stationIndex, bladeIndex) = dLift_N;
        sectionDrag_N(stationIndex, bladeIndex) = dDrag_N;
        sectionDynamicPressure_Pa(stationIndex, bladeIndex) = dynamicPressureSection_Pa;
        sectionAngleOfAttack_rad(stationIndex, bladeIndex) = angleOfAttack_rad;
        sectionPitch_rad(stationIndex, bladeIndex) = localPitch_rad(stationIndex);
        sectionControlPitch_rad(stationIndex, bladeIndex) = controlPitch_rad;
        sectionInflowAngle_rad(stationIndex, bladeIndex) = inflowAngle_rad;
        sectionTangentialVelocity_mps(stationIndex, bladeIndex) = tangentialVelocity_mps;
        sectionAxialVelocity_mps(stationIndex, bladeIndex) = axialVelocity_mps;
        sectionRelativeVelocity_mps(stationIndex, bladeIndex) = relativeSpeed_mps;
        sectionLiftCoefficient(stationIndex, bladeIndex) = cl;
        sectionDragCoefficient(stationIndex, bladeIndex) = cd;
        sectionMomentCoefficient(stationIndex, bladeIndex) = cm;
        sectionForceVectorsShaft_N(:, stationIndex, bladeIndex) = sectionForceVectorShaft_N;
        sectionMomentVectorsShaft_Nm(:, stationIndex, bladeIndex) = sectionPitchMomentVectorShaft_Nm;
        sectionPositionVectorsShaft_m(:, stationIndex, bladeIndex) = sectionPositionVectorShaft_m;
        sectionRelativeVelocityVectorsShaft_mps(:, stationIndex, bladeIndex) = relativeVelocityVectorShaft_mps;

        sectionInputs(bladeIndex).relativeVelocityVectorShaft_mps(:, stationIndex) = relativeVelocityVectorShaft_mps;
        sectionInputs(bladeIndex).relativeSpeed_mps(stationIndex) = relativeSpeed_mps;
        sectionInputs(bladeIndex).inflowAngle_rad(stationIndex) = inflowAngle_rad;

        hubAeroForcesShaft_N = hubAeroForcesShaft_N + sectionForceVectorShaft_N;
        hubAeroMomentsShaft_Nm = hubAeroMomentsShaft_Nm ...
            + cross(sectionPositionVectorShaft_m, sectionForceVectorShaft_N) ...
            + sectionPitchMomentVectorShaft_Nm;

        for modeIndex = 1:nModesPerBlade
            switch modeFamilies(modeIndex)
                case "flap"
                    generalizedLoadsPerBlade_Nm(modeIndex, bladeIndex) = generalizedLoadsPerBlade_Nm(modeIndex, bladeIndex) ...
                        + dNormal_N * flapShape_m_per_rad(stationIndex, modeIndex);
                case "lag"
                    generalizedLoadsPerBlade_Nm(modeIndex, bladeIndex) = generalizedLoadsPerBlade_Nm(modeIndex, bladeIndex) ...
                        - tangentialDirectionSign * dTangential_N * lagShape_m_per_rad(stationIndex, modeIndex);
                case "torsion"
                    generalizedLoadsPerBlade_Nm(modeIndex, bladeIndex) = generalizedLoadsPerBlade_Nm(modeIndex, bladeIndex) ...
                        + dPitchMoment_Nm * torsionShape_rad_per_rad(stationIndex, modeIndex);
            end
        end
    end
end

aeroLoads.model = cfg.aero.model;
aeroLoads.bladeAzimuth_rad = bladeAzimuth_rad;
aeroLoads.inputs.sectionInputs = sectionInputs;
aeroLoads.inputs.airDensity_kg_m3 = rho_kg_m3;
aeroLoads.inputs.controls.collective_deg = cfg.controls.collective_deg;
aeroLoads.inputs.controls.lateralCyclic_deg = cfg.controls.lateralCyclic_deg;
aeroLoads.inputs.controls.longitudinalCyclic_deg = cfg.controls.longitudinalCyclic_deg;
aeroLoads.inputs.controls.pitchLaw = cfg.controls.pitchConvention;
aeroLoads.inputs.rotorDir = rotorDir;
aeroLoads.inputs.psiConvention = cfg.rotor.psiConvention;
aeroLoads.inputs.geometry.radialStations_m = radialStations_m;
aeroLoads.inputs.geometry.chord_m = chord_m;
aeroLoads.inputs.geometry.elementWidths_m = elementWidths_m;
aeroLoads.sectionNormalForce_N = sectionNormalForce_N;
aeroLoads.sectionTangentialForce_N = sectionTangentialForce_N;
aeroLoads.sectionAeroMoment_Nm = sectionAeroMoment_Nm;
aeroLoads.sectionLift_N = sectionLift_N;
aeroLoads.sectionDrag_N = sectionDrag_N;
aeroLoads.sectionDynamicPressure_Pa = sectionDynamicPressure_Pa;
aeroLoads.sectionAngleOfAttack_rad = sectionAngleOfAttack_rad;
aeroLoads.sectionPitch_rad = sectionPitch_rad;
aeroLoads.sectionTwist_rad = sectionTwist_rad;
aeroLoads.sectionControlPitch_rad = sectionControlPitch_rad;
aeroLoads.sectionInflowAngle_rad = sectionInflowAngle_rad;
aeroLoads.sectionTangentialVelocity_mps = sectionTangentialVelocity_mps;
aeroLoads.sectionAxialVelocity_mps = sectionAxialVelocity_mps;
aeroLoads.sectionRelativeVelocity_mps = sectionRelativeVelocity_mps;
aeroLoads.sectionLiftCoefficient = sectionLiftCoefficient;
aeroLoads.sectionDragCoefficient = sectionDragCoefficient;
aeroLoads.sectionMomentCoefficient = sectionMomentCoefficient;
aeroLoads.sectionForceVectorsShaft_N = sectionForceVectorsShaft_N;
aeroLoads.sectionMomentVectorsShaft_Nm = sectionMomentVectorsShaft_Nm;
aeroLoads.sectionPositionVectorsShaft_m = sectionPositionVectorsShaft_m;
aeroLoads.sectionRelativeVelocityVectorsShaft_mps = sectionRelativeVelocityVectorsShaft_mps;
aeroLoads.generalizedLoadsPerBlade_Nm = generalizedLoadsPerBlade_Nm;
aeroLoads.generalizedLoadsVector_Nm = generalizedLoadsPerBlade_Nm(:);
aeroLoads.hubAeroForcesShaft_N = hubAeroForcesShaft_N;
aeroLoads.hubAeroMomentsShaft_Nm = hubAeroMomentsShaft_Nm;
aeroLoads.interfaces.bemt.enabled = cfg.aero.bemt.enabled;
aeroLoads.interfaces.bemt.placeholder = cfg.aero.bemt.interface;
aeroLoads.interfaces.dynamicInflow.enabled = cfg.aero.dynamicInflow.enabled;
aeroLoads.interfaces.dynamicInflow.placeholder = cfg.aero.dynamicInflow.interface;
aeroLoads.kinematicConvention.psiTimeLaw = operatingState.kinematicConventions.psiTimeLaw;
aeroLoads.kinematicConvention.azimuthDefinition = operatingState.kinematicConventions.azimuthDefinition;
aeroLoads.kinematicConvention.rotorDirDefinition = operatingState.kinematicConventions.rotorDirDefinition;
aeroLoads.assumptions = [
    "Lift uses a linear lift slope with clipping at |Cl| <= ClMax."
    "Drag uses a quadratic polar Cd = Cd0 + Cd2*Cl^2."
    "Pitching moment uses a linear placeholder Cm model."
    "Induced velocity is currently a scalar uniform placeholder from operatingState."
    ];
end

function [cl, cd, cm] = local_airfoil_placeholder(cfg, angleOfAttack_rad)
%LOCAL_AIRFOIL_PLACEHOLDER Evaluate the first-version placeholder airfoil model.
% Inputs:
%   cfg [struct] Full analysis configuration with cfg.blade.airfoil fields.
%   angleOfAttack_rad [scalar] Local angle of attack [rad].
% Outputs:
%   cl, cd, cm [-] Placeholder airfoil coefficients.

alphaRelative_rad = angleOfAttack_rad - deg2rad(cfg.blade.airfoil.alpha0_deg);
cl = cfg.blade.airfoil.cla_rad_inv * alphaRelative_rad;
cl = min(max(cl, -cfg.blade.airfoil.clMax), cfg.blade.airfoil.clMax);
cd = cfg.blade.airfoil.cd0 + cfg.blade.airfoil.cd2 * cl ^ 2;
cm = cfg.blade.airfoil.cm0 + cfg.blade.airfoil.cmAlpha_rad_inv * alphaRelative_rad;
end

function stateByBlade = local_reshape_state(stateValues, nModesPerBlade, nBlades)
%LOCAL_RESHAPE_STATE Convert vector or matrix state input to [Nmodes x Nb].
% Units:
%   The returned array carries the same units as the input stateValues.

if ismatrix(stateValues) && all(size(stateValues) == [nModesPerBlade, nBlades])
    stateByBlade = stateValues;
    return;
end

stateVector = stateValues(:);
expectedLength = nModesPerBlade * nBlades;
if numel(stateVector) ~= expectedLength
    error("Modal state length mismatch. Expected %d entries, received %d.", expectedLength, numel(stateVector));
end

stateByBlade = reshape(stateVector, nModesPerBlade, nBlades);
end
