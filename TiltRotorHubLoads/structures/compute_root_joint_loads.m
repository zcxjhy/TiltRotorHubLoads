function rootJointLoads = compute_root_joint_loads(vehicleModel, modalState)
%COMPUTE_ROOT_JOINT_LOADS Compute equivalent elastic-bearing root moments.
% Inputs:
%   vehicleModel [struct] Reduced-order vehicle model with:
%       .rootJoint.K_root_Nm_rad [3x3] Root stiffness matrix [N*m/rad]
%       .rootJoint.C_root_Nms_rad [3x3] Root damping matrix [N*m*s/rad]
%       .bladeModal.perBlade.rootRotationMap_rad_per_rad [3x4] Map from blade
%           modal coordinates to root rotations [rad/rad-equivalent]
%   modalState [struct] Modal state container.
%       .q_rad [vector or matrix] Generalized coordinates [rad-equivalent]
%       .qd_rad_s [vector or matrix] Generalized rates [rad/s]
% Outputs:
%   rootJointLoads [struct] Root-joint equivalent quantities.
%       .rotations_rad [3xNb] Root rotations [rad] in the fixed order:
%           [flap rotation; lag rotation; torsion rotation]
%       .rotationRates_rad_s [3xNb] Root angular rates [rad/s]
%       .stiffnessMoments_Nm [3xNb] Restoring moments from K_root [N*m]
%       .dampingMoments_Nm [3xNb] Damping moments from C_root [N*m]
%       .elasticMoments_Nm [3xNb] Total root moments = stiffness + damping [N*m]
%       .generalizedLoads_Nm [4xNb] Total generalized root loads [N*m]
%
% Sign convention:
%   - positive flap rotation: blade tip moves toward +z_S
%   - positive lag rotation: blade tip moves toward +e_psi
%   - positive torsion rotation: local pitch angle increases
%   K_root and C_root support full non-diagonal coupling terms in this
%   fixed rotation order [flap; lag; torsion].

nModesPerBlade = vehicleModel.bladeModal.nModesPerBlade;
nBlades = vehicleModel.bladeModal.nBlades;
rootRotationMap = vehicleModel.bladeModal.perBlade.rootRotationMap_rad_per_rad;

qByBlade_rad = local_reshape_state(modalState.q_rad, nModesPerBlade, nBlades);
qdByBlade_rad_s = local_reshape_state(modalState.qd_rad_s, nModesPerBlade, nBlades);

rotations_rad = zeros(3, nBlades);
rotationRates_rad_s = zeros(3, nBlades);
stiffnessMoments_Nm = zeros(3, nBlades);
dampingMoments_Nm = zeros(3, nBlades);
elasticMoments_Nm = zeros(3, nBlades);
generalizedStiffnessLoads_Nm = zeros(nModesPerBlade, nBlades);
generalizedDampingLoads_Nm = zeros(nModesPerBlade, nBlades);
generalizedLoads_Nm = zeros(nModesPerBlade, nBlades);

for bladeIndex = 1:nBlades
    qBlade_rad = qByBlade_rad(:, bladeIndex);
    qdBlade_rad_s = qdByBlade_rad_s(:, bladeIndex);

    thetaRoot_rad = rootRotationMap * qBlade_rad;
    thetaDotRoot_rad_s = rootRotationMap * qdBlade_rad_s;

    stiffnessMoment_Nm = vehicleModel.rootJoint.K_root_Nm_rad * thetaRoot_rad;
    dampingMoment_Nm = vehicleModel.rootJoint.C_root_Nms_rad * thetaDotRoot_rad_s;
    totalMoment_Nm = stiffnessMoment_Nm + dampingMoment_Nm;

    rotations_rad(:, bladeIndex) = thetaRoot_rad;
    rotationRates_rad_s(:, bladeIndex) = thetaDotRoot_rad_s;
    stiffnessMoments_Nm(:, bladeIndex) = stiffnessMoment_Nm;
    dampingMoments_Nm(:, bladeIndex) = dampingMoment_Nm;
    elasticMoments_Nm(:, bladeIndex) = totalMoment_Nm;

    generalizedStiffnessLoads_Nm(:, bladeIndex) = -rootRotationMap.' * stiffnessMoment_Nm;
    generalizedDampingLoads_Nm(:, bladeIndex) = -rootRotationMap.' * dampingMoment_Nm;
    generalizedLoads_Nm(:, bladeIndex) = -rootRotationMap.' * totalMoment_Nm;
end

rootJointLoads.axisOrder = {"flap", "lag", "torsion"};
rootJointLoads.units.rotation = "rad";
rootJointLoads.units.rotationRate = "rad/s";
rootJointLoads.units.rootMoment = "N*m";
rootJointLoads.units.generalizedLoad = "N*m";
rootJointLoads.signConvention.flap = "positive flap rotation means blade tip moves toward +z_S";
rootJointLoads.signConvention.lag = "positive lag rotation means blade tip moves toward +e_psi";
rootJointLoads.signConvention.torsion = "positive torsion rotation increases local pitch angle";
rootJointLoads.K_root_Nm_rad = vehicleModel.rootJoint.K_root_Nm_rad;
rootJointLoads.C_root_Nms_rad = vehicleModel.rootJoint.C_root_Nms_rad;
rootJointLoads.rotations_rad = rotations_rad;
rootJointLoads.rotationRates_rad_s = rotationRates_rad_s;
rootJointLoads.stiffnessMoments_Nm = stiffnessMoments_Nm;
rootJointLoads.dampingMoments_Nm = dampingMoments_Nm;
rootJointLoads.restoringMoments_Nm = stiffnessMoments_Nm;
rootJointLoads.elasticMoments_Nm = elasticMoments_Nm;
rootJointLoads.generalizedStiffnessLoads_Nm = generalizedStiffnessLoads_Nm;
rootJointLoads.generalizedDampingLoads_Nm = generalizedDampingLoads_Nm;
rootJointLoads.generalizedLoads_Nm = generalizedLoads_Nm;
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
