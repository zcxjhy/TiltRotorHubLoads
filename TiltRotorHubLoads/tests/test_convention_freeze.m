function test_convention_freeze()
%TEST_CONVENTION_FREEZE Verify frozen frame, azimuth, cyclic, and thrust conventions.
% Inputs:
%   None.
% Outputs:
%   None. Raises an assertion error on failure.
% Units:
%   Angles are in [rad] or [deg] as indicated in the checked interfaces.

setup_project_paths();

cfg = default_config();
cfg.output.saveResults = false;

vehicleModel = build_vehicle_model(cfg);
operatingState = compute_operating_state(cfg, vehicleModel);

assert(strcmp(cfg.loads.referenceFrame, "shaft_fixed_nonrotating_frame_S"), ...
    "Default final output frame must be shaft-fixed non-rotating frame S.");
assert(operatingState.kinematicConventions.rotorDir == cfg.rotor.rotorDir, ...
    "rotorDir was not propagated consistently into operatingState.");
assert(strcmp(operatingState.kinematicConventions.psiTimeLaw, "psi(t) = psi0 + rotorDir * Omega * t"), ...
    "psi time law is not frozen to the required convention.");
assert(norm(operatingState.transforms.R_SB * operatingState.transforms.R_BS - eye(3), "fro") < 1.0e-12, ...
    "Body/shaft transform pair is inconsistent.");

zeroState.q_rad = zeros(vehicleModel.bladeModal.nStates, 1);
zeroState.qd_rad_s = zeros(vehicleModel.bladeModal.nStates, 1);

cfgLong = cfg;
cfgLong.controls.collective_deg = 0.0;
cfgLong.controls.longitudinalCyclic_deg = 1.0;
cfgLong.controls.lateralCyclic_deg = 0.0;
vehicleLong = build_vehicle_model(cfgLong);
operatingStateLong = compute_operating_state(cfgLong, vehicleLong);
aeroPsi0 = compute_aero_loads(cfgLong, vehicleLong, operatingStateLong, 0.0, zeroState);
assert(abs(aeroPsi0.sectionControlPitch_rad(1, 1) - deg2rad(1.0)) < 1.0e-12, ...
    "theta_long must map to the cos(psi) term and increase pitch at psi = 0.");

cfgLat = cfg;
cfgLat.controls.collective_deg = 0.0;
cfgLat.controls.longitudinalCyclic_deg = 0.0;
cfgLat.controls.lateralCyclic_deg = 1.0;
vehicleLat = build_vehicle_model(cfgLat);
operatingStateLat = compute_operating_state(cfgLat, vehicleLat);
aeroPsi90 = compute_aero_loads(cfgLat, vehicleLat, operatingStateLat, pi / 2.0, zeroState);
assert(abs(aeroPsi90.sectionControlPitch_rad(1, 1) - deg2rad(1.0)) < 1.0e-12, ...
    "theta_lat must map to the sin(psi) term and increase pitch at psi = 90 deg.");

cfgDir = cfg;
cfgDir.trim.enable = false;
cfgDir.solver.minRevolutions = 1;
cfgDir.solver.maxRevolutions = 1;
cfgDir.solver.azimuthStep_deg = 30.0;
cfgDir.rotor.azimuthStep_deg = 30.0;

vehiclePos = build_vehicle_model(cfgDir);
operatingStatePos = compute_operating_state(cfgDir, vehiclePos);
responsePos = run_periodic_response(cfgDir, vehiclePos, operatingStatePos);
assert(responsePos.azimuth_rad(2) > responsePos.azimuth_rad(1), ...
    "rotorDir = +1 must advance psi in the positive direction.");

cfgDir.rotor.rotorDir = -1;
vehicleNeg = build_vehicle_model(cfgDir);
operatingStateNeg = compute_operating_state(cfgDir, vehicleNeg);
responseNeg = run_periodic_response(cfgDir, vehicleNeg, operatingStateNeg);
assert(responseNeg.azimuth_rad(2) < responseNeg.azimuth_rad(1), ...
    "rotorDir = -1 must march psi opposite the positive azimuth direction.");

results = run_case(cfg, struct("verbose", false));
assert(strcmp(results.loadHistory.referenceFrame, "shaft_fixed_nonrotating_frame_S"), ...
    "Final default hub loads must be reported in frame S.");
assert(all(abs(results.loadHistory.thrust_N + results.loadHistory.loads_N_Nm(3, :)) < 1.0e-10), ...
    "Final default thrust must satisfy thrust = -Fz_S.");
assert(strcmp(results.summary.outputReferenceFrame, "shaft_fixed_nonrotating_frame_S"), ...
    "Summary output frame is inconsistent with the frozen S-frame convention.");

disp("test_convention_freeze passed.");
end
