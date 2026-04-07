function vehicleModel = build_vehicle_model(cfg)
%BUILD_VEHICLE_MODEL Assemble the first-version reduced-order rotor model.
% Inputs:
%   cfg [struct] Full analysis configuration. Units follow default_config().
% Outputs:
%   vehicleModel [struct] Vehicle and rotor reduced-order model.
%       .rotor [struct] Rotor kinematics and azimuth bookkeeping.
%       .blade [struct] Blade geometry and airfoil placeholder data.
%       .bladeModal [struct] Modal model returned by build_blade_modal_model().
%       .rootJoint [struct] Equivalent root elastic-bearing matrices.
%
% Notes:
%   This model does not introduce ideal flap or lag hinges. Root compliance
%   is represented only through the equivalent 3x3 stiffness and damping
%   matrices acting on flap, lag, and torsion root rotations.

bladeModalModel = build_blade_modal_model(cfg);
bladeAzimuthOffsets_rad = (0:cfg.rotor.numBlades - 1) * (2.0 * pi / cfg.rotor.numBlades);

vehicleModel.rotor = cfg.rotor;
vehicleModel.rotor.bladeAzimuthOffsets_rad = bladeAzimuthOffsets_rad(:).';
vehicleModel.rotor.referenceAzimuth_rad = deg2rad(cfg.rotor.referenceAzimuth_deg);
vehicleModel.rotor.rotorDir = cfg.rotor.rotorDir;
vehicleModel.rotor.outputFrame = cfg.loads.referenceFrame;
vehicleModel.rotor.referenceBladeIndex = 1;
vehicleModel.rotor.psiTimeLaw = cfg.rotor.psiTimeLaw;

vehicleModel.blade.geometry = cfg.blade.geometry;
vehicleModel.blade.airfoil = cfg.blade.airfoil;
vehicleModel.bladeModal = bladeModalModel;

vehicleModel.rootJoint.axisLabels = cfg.rootJoint.axisLabels;
vehicleModel.rootJoint.K_root_Nm_rad = cfg.rootJoint.stiffnessMatrix_Nm_rad;
vehicleModel.rootJoint.C_root_Nms_rad = cfg.rootJoint.dampingMatrix_Nms_rad;
vehicleModel.rootJoint.notes = cfg.rootJoint.notes;

vehicleModel.aero.model = cfg.aero.model;
vehicleModel.aero.bemt = cfg.aero.bemt;
vehicleModel.aero.dynamicInflow = cfg.aero.dynamicInflow;
vehicleModel.aero.uniformInducedVelocity_mps = cfg.aero.uniformInducedVelocity_mps;
vehicleModel.aero.transitionInducedVelocity_mps = cfg.aero.transitionInducedVelocity_mps;
vehicleModel.aero.cruiseInducedVelocity_mps = cfg.aero.cruiseInducedVelocity_mps;

vehicleModel.frames.inertial.name = "I";
vehicleModel.frames.inertial.description = "Auxiliary inertial flight-condition bookkeeping frame. See compute_operating_state() for the current placeholder implementation details.";
vehicleModel.frames.body.name = "B";
vehicleModel.frames.body.description = "Body frame B uses FRD: x_B forward, y_B right, z_B down.";
vehicleModel.frames.shaft.name = "S";
vehicleModel.frames.shaft.description = "Shaft-fixed non-rotating frame S. +z_S points from hub center toward downstream/wake. x_S is the projection of +x_B onto the rotor disk plane. y_S = z_S x x_S.";
vehicleModel.frames.hub.name = "H";
vehicleModel.frames.hub.description = "Hub rotating frame H. The H basis is obtained by rotating S about +z_S by azimuth psi. Coordinate transform S->H uses Rz(-psi).";
vehicleModel.frames.blade.name = "L_b";
vehicleModel.frames.blade.description = "Blade local frame L_b uses e_r root-to-tip, e_c leading-edge-to-trailing-edge, and e_n = e_r x e_c.";

vehicleModel.notes = "First-version vehicle model supports hover, low-speed forward flight, cruise, and transition with fixed rotor tilt input.";
end
