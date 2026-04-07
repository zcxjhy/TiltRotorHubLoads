function cfg = default_config()
%DEFAULT_CONFIG Build the default tiltrotor hub-load analysis configuration.
% Inputs:
%   None.
% Outputs:
%   cfg [struct] Analysis configuration container.
%       Angles in configuration are in [deg].
%       Forces are in [N].
%       Moments are in [N*m].
%       Speeds are in [m/s].
%       Angular speeds are in [rad/s].
%
% Notes:
%   The frozen first-version conventions use:
%   - body frame B = FRD, with x_B forward, y_B right, z_B down
%   - shaft frame S = non-rotating shaft-fixed frame with +z_S downstream
%   - final default hub-load output in shaft-fixed non-rotating frame S
%   Therefore the engineering thrust scalar is defined as thrust = -Fz_S.

projectRoot = fileparts(fileparts(mfilename("fullpath")));

cfg.meta.projectName = "TiltRotorHubLoads";
cfg.meta.version = "0.2.0-core-v1";
cfg.meta.projectRoot = projectRoot;
cfg.meta.notes = "Placeholder data. Replace with identified values before validation use.";

cfg.case.name = "baseline_hover";
cfg.case.regime = "hover";
cfg.case.description = "TODO: replace with a validated reference case.";

cfg.flight.altitude_m = 0.0;
cfg.flight.density_kg_m3 = 1.225;
cfg.flight.trueAirspeed_mps = 0.0;
cfg.flight.sideslip_deg = 0.0;
cfg.flight.climbRate_mps = 0.0;
cfg.flight.flightPathAngle_deg = 0.0;
cfg.flight.rotorTilt_deg = 90.0;
cfg.flight.shaftAngle_deg = 0.0;
cfg.flight.tiltSchedule = "fixed";
cfg.flight.bodyAttitude_deg = [0.0, 0.0, 0.0];

cfg.rotor.numRotors = 2;
cfg.rotor.numBlades = 3;
cfg.rotor.radius_m = 4.50;
cfg.rotor.hubRadius_m = 0.55;
cfg.rotor.angularSpeed_rad_s = 35.0;
cfg.rotor.azimuthStep_deg = 5.0;
cfg.rotor.harmonicOrders = 0:6;
cfg.rotor.rotorDir = +1;
cfg.rotor.rotationSense = "compatibility_only__use_rotorDir";
cfg.rotor.referenceAzimuth_deg = 0.0;
cfg.rotor.psiConvention = "psi = 0 at reference blade on +x_S; positive about +z_S from +x_S toward +y_S";
cfg.rotor.psiTimeLaw = "psi(t) = psi0 + rotorDir * Omega * t";

cfg.controls.collective_deg = 10.0;
cfg.controls.lateralCyclic_deg = 0.0;
cfg.controls.longitudinalCyclic_deg = 0.0;
cfg.controls.pitchConvention = "theta(psi) = theta0 + theta_long*cos(psi) + theta_lat*sin(psi)";
cfg.controls.pitchConventionExpanded = ...
    "theta(psi) = collective + longitudinal*cos(psi) + lateral*sin(psi)";
cfg.controls.phaseConventionNotes = [
    "theta0 = collective"
    "theta_long > 0 increases pitch at psi = 0, i.e. blade at +x_S"
    "theta_lat > 0 increases pitch at psi = 90 deg, i.e. blade at +y_S"
    ];

numStations = 12;
spanBoundaries_m = linspace(cfg.rotor.hubRadius_m, cfg.rotor.radius_m, numStations + 1).';
radialStations_m = 0.5 * (spanBoundaries_m(1:end-1) + spanBoundaries_m(2:end));
elementWidths_m = diff(spanBoundaries_m);
eta = (radialStations_m - cfg.rotor.hubRadius_m) ./ max(cfg.rotor.radius_m - cfg.rotor.hubRadius_m, eps);

cfg.blade.geometry.radialStations_m = radialStations_m;
cfg.blade.geometry.elementWidths_m = elementWidths_m;
cfg.blade.geometry.normalizedRadius = eta;
cfg.blade.geometry.chord_m = 0.46 - 0.12 * eta;
cfg.blade.geometry.twist_deg = 14.0 - 18.0 * eta;
cfg.blade.geometry.pitchAxisOffset_c = 0.05 * ones(numStations, 1);
cfg.blade.geometry.referenceElasticAxis_c = 0.30 * ones(numStations, 1);
cfg.blade.geometry.notes = "Planform and twist are placeholders for first-pass implementation.";

cfg.blade.airfoil.cla_rad_inv = 2.0 * pi;
cfg.blade.airfoil.alpha0_deg = -2.0;
cfg.blade.airfoil.clMax = 1.30;
cfg.blade.airfoil.cd0 = 0.012;
cfg.blade.airfoil.cd2 = 0.020;
cfg.blade.airfoil.cm0 = -0.020;
cfg.blade.airfoil.cmAlpha_rad_inv = -0.030;
cfg.blade.airfoil.notes = "Linear lift and quadratic drag polar placeholders.";

cfg.blade.modal.numFlapModes = 2;
cfg.blade.modal.numLagModes = 1;
cfg.blade.modal.numTorsionModes = 1;
cfg.blade.modal.numModes = 4;
cfg.blade.modal.numModesPerBlade = 4;
cfg.blade.modal.modeNames = {"flap1", "flap2", "lag1", "torsion1"};
cfg.blade.modal.coordinateFamilies = {"flap", "flap", "lag", "torsion"};
cfg.blade.modal.generalizedInertia_kg_m2 = [145.0; 62.0; 118.0; 38.0];
cfg.blade.modal.naturalFrequencies_rad_s = [16.0; 34.0; 11.0; 52.0];
cfg.blade.modal.dampingRatios = [0.030; 0.035; 0.025; 0.020];
cfg.blade.modal.rootRotationMap_rad_per_rad = [
    0.80, 0.24, 0.00, 0.00
    0.00, 0.00, 0.88, 0.00
    0.02, 0.01, 0.00, 1.00
    ];
cfg.blade.modal.notes = "q coordinates are rad-equivalent generalized coordinates for each blade.";

cfg.rootJoint.axisLabels = {"flap", "lag", "torsion"};
cfg.rootJoint.stiffnessMatrix_Nm_rad = [
    8.0e5, 2.0e4, 1.5e4
    2.0e4, 5.5e5, 1.0e4
    1.5e4, 1.0e4, 2.2e5
    ];
cfg.rootJoint.dampingMatrix_Nms_rad = [
    1.6e4, 2.5e2, 2.0e2
    2.5e2, 1.2e4, 1.5e2
    2.0e2, 1.5e2, 6.0e3
    ];
cfg.rootJoint.notes = "TODO: replace with test-identified equivalent elastic bearing matrices including coupling terms.";

cfg.aero.model = "quasi_steady_blade_element_v1";
cfg.aero.referenceArea_m2 = pi * cfg.rotor.radius_m ^ 2;
cfg.aero.uniformInducedVelocity_mps = 6.0;
cfg.aero.transitionInducedVelocity_mps = 3.0;
cfg.aero.cruiseInducedVelocity_mps = 1.0;
cfg.aero.bemt.enabled = false;
cfg.aero.bemt.interface = "TODO: replace with BEMT inflow/induced-velocity closure.";
cfg.aero.dynamicInflow.enabled = false;
cfg.aero.dynamicInflow.interface = "TODO: replace with Pitt-Peters or Peters-He dynamic inflow.";
cfg.aero.notes = "First-version aerodynamics use quasi-steady blade element loads with placeholder airfoil data.";

cfg.solver.integrationMethod = "semi_implicit_euler";
cfg.solver.azimuthStep_deg = cfg.rotor.azimuthStep_deg;
cfg.solver.minRevolutions = 3;
cfg.solver.maxRevolutions = 12;
cfg.solver.periodicTolerance = 5.0e-4;
cfg.solver.maxIterations = 25;
cfg.solver.initialState.q0_rad = zeros(cfg.rotor.numBlades * cfg.blade.modal.numModesPerBlade, 1);
cfg.solver.initialState.qd0_rad_s = zeros(cfg.rotor.numBlades * cfg.blade.modal.numModesPerBlade, 1);

cfg.trim.enable = true;
cfg.trim.maxIterations = 8;
cfg.trim.residualTolerance = [150.0; 250.0; 250.0];
cfg.trim.targetChannels = {"Fz_0P_N", "Mx_0P_Nm", "My_0P_Nm"};
cfg.trim.targetValues = [-6.0e4; 0.0; 0.0];
cfg.trim.targetFrame = "shaft_fixed_nonrotating_frame_S";
cfg.trim.thrustDefinition = "thrust = -Fz_S";
cfg.trim.controlLabels = {"collective_deg", "lateralCyclic_deg", "longitudinalCyclic_deg"};
cfg.trim.controlFields = {"collective_deg", "lateralCyclic_deg", "longitudinalCyclic_deg"};
cfg.trim.useFiniteDifferenceJacobian = true;
cfg.trim.finiteDifferenceStep_deg = [0.20; 0.15; 0.15];
cfg.trim.maxControlUpdate_deg = [1.50; 0.80; 0.80];
cfg.trim.controlUpdateGain = 0.6;
cfg.trim.newtonRegularization = 1.0e-6;
cfg.trim.sensitivityMatrix = [
    -6.0e3, 0.0, 0.0
    0.0, 3.2e2, 4.5e1
    0.0, 4.5e1, 3.2e2
    ];
cfg.trim.notes = "Placeholder trim settings. Prefer finite-difference Jacobian until analytic derivatives are available.";

cfg.loads.componentOrder = {"Fx", "Fy", "Fz", "Mx", "My", "Mz"};
cfg.loads.referenceFrame = "shaft_fixed_nonrotating_frame_S";
cfg.loads.compatibilityDebugFrame = "hub_rotating_frame_H";
cfg.loads.bodyFrameInterface = "TODO: use R_BS from operatingState.transforms to transform S-frame loads to body frame B";
cfg.loads.thrustDefinition = "thrust = -Fz_S";

cfg.output.saveResults = false;
cfg.output.resultsFile = fullfile(projectRoot, "data", "last_run_results.mat");
end
