function operatingState = compute_operating_state(cfg, vehicleModel)
%COMPUTE_OPERATING_STATE Derive flight condition, frame relations, and regime data.
% Inputs:
%   cfg [struct] Full analysis configuration.
%   vehicleModel [struct] Reduced-order vehicle model. Rotor geometry and
%       frame bookkeeping are used here.
% Outputs:
%   operatingState [struct] Derived operating quantities and frame relations.
%       .regime [char] Resolved regime label.
%       .tilt_rad [scalar] Fixed rotor tilt angle in [rad].
%       .airVelocityInertial_mps [3x1] Relative air velocity in inertial frame I [m/s].
%       .airVelocityBody_mps [3x1] Relative air velocity in body frame B [m/s].
%       .airVelocityShaft_mps [3x1] Relative air velocity in shaft frame S [m/s].
%       .advanceRatio [-] In-plane advance ratio.
%       .inflowRatio [-] Axial inflow ratio using +z_S downstream.
%       .transforms [struct] Rotation matrices between I, B, S, H, and blade-local frames.
%
% Frozen frame definitions:
%   I: auxiliary inertial flight-condition bookkeeping frame.
%   B: body frame, FRD, with x_B forward, y_B right, z_B down.
%   S: shaft-fixed non-rotating rotor-axis frame. The origin is the hub
%      center. +z_S points from hub center toward downstream/wake. +x_S is
%      the projection of +x_B onto the rotor disk plane. +y_S = z_S x x_S.
%   H: hub rotating frame. The H basis is obtained by rotating the S basis
%      about +z_S by azimuth psi. Coordinate transform from S to H is Rz(-psi).
%   L_b: blade local frame for blade b. e_r is root-to-tip, e_c is
%      leading-edge-to-trailing-edge, and e_n = e_r x e_c.
%
% Frozen azimuth and cyclic-pitch convention:
%   - psi = 0 when the reference blade lies on +x_S
%   - positive psi follows the right-hand rule about +z_S from +x_S toward +y_S
%   - physical rotation direction is handled only by rotorDir
%   - psi(t) = psi0 + rotorDir * Omega * t
%   - theta(psi) = theta0 + theta_long*cos(psi) + theta_lat*sin(psi)

tilt_rad = deg2rad(cfg.flight.rotorTilt_deg);
shaftAngle_rad = deg2rad(cfg.flight.shaftAngle_deg);
flightPathAngle_rad = deg2rad(cfg.flight.flightPathAngle_deg);
sideslip_rad = deg2rad(cfg.flight.sideslip_deg);
bodyAttitude_rad = deg2rad(cfg.flight.bodyAttitude_deg(:));
roll_rad = bodyAttitude_rad(1);
pitch_rad = bodyAttitude_rad(2);
yaw_rad = bodyAttitude_rad(3);

trueAirspeed_mps = cfg.flight.trueAirspeed_mps;
climbRate_mps = cfg.flight.climbRate_mps;
omegaR_mps = vehicleModel.rotor.angularSpeed_rad_s * vehicleModel.rotor.radius_m;
rotorDir = local_resolve_rotor_dir(cfg.rotor);

R_BI = local_rotz(yaw_rad) * local_roty(pitch_rad) * local_rotx(roll_rad);
R_IB = R_BI.';
R_SB = local_body_to_shaft_rotation(tilt_rad, shaftAngle_rad);
R_BS = R_SB.';
R_SI = R_SB * R_BI;
R_IS = R_SI.';

airVelocityInertial_mps = [
    -trueAirspeed_mps * cos(flightPathAngle_rad)
    0.0
    trueAirspeed_mps * sin(flightPathAngle_rad)
    ];

airVelocityBody_mps = R_BI * airVelocityInertial_mps;
airVelocityBody_mps(2) = airVelocityBody_mps(2) + trueAirspeed_mps * sin(sideslip_rad);
airVelocityBody_mps(1) = sign(airVelocityBody_mps(1) + eps) * max(abs(airVelocityBody_mps(1)), abs(trueAirspeed_mps * cos(sideslip_rad)));
airVelocityBody_mps(3) = airVelocityBody_mps(3) + climbRate_mps;

inducedVelocity_mps = local_induced_velocity(cfg, trueAirspeed_mps, tilt_rad);
airVelocityShaft_mps = R_SB * airVelocityBody_mps + [0.0; 0.0; inducedVelocity_mps];
inPlaneVelocityShaft_mps = [airVelocityShaft_mps(1); airVelocityShaft_mps(2); 0.0];
diskPlaneSpeed_mps = norm(inPlaneVelocityShaft_mps(1:2));
shaftAxisSpeed_mps = airVelocityShaft_mps(3);

regimeWeights = local_regime_weights(cfg.case.regime, trueAirspeed_mps, cfg.flight.rotorTilt_deg);
resolvedRegime = local_resolve_regime(cfg.case.regime, regimeWeights);

bladeAzimuthOffsets_rad = vehicleModel.rotor.bladeAzimuthOffsets_rad(:);
referenceAzimuth_rad = vehicleModel.rotor.referenceAzimuth_rad;
R_HS_reference = local_rotz(-referenceAzimuth_rad);
R_SH_reference = R_HS_reference.';
R_LS_reference = zeros(3, 3, numel(bladeAzimuthOffsets_rad));
R_SL_reference = zeros(3, 3, numel(bladeAzimuthOffsets_rad));

for bladeIndex = 1:numel(bladeAzimuthOffsets_rad)
    bladeAzimuth_rad = referenceAzimuth_rad + bladeAzimuthOffsets_rad(bladeIndex);
    R_LS_reference(:, :, bladeIndex) = local_blade_from_shaft_rotation(bladeAzimuth_rad);
    R_SL_reference(:, :, bladeIndex) = R_LS_reference(:, :, bladeIndex).';
end

operatingState.caseName = cfg.case.name;
operatingState.requestedRegime = cfg.case.regime;
operatingState.regime = resolvedRegime;
operatingState.supportedRegimes = {
    "hover"
    "low_speed_forward_flight"
    "low_speed_helicopter_mode_forward_flight"
    "airplane_forward_flight"
    "airplane_mode_forward_flight"
    "wing_borne_cruise"
    "transition"
    };
operatingState.tiltSchedule = cfg.flight.tiltSchedule;
operatingState.tilt_rad = tilt_rad;
operatingState.shaftAngle_rad = shaftAngle_rad;
operatingState.flightPathAngle_rad = flightPathAngle_rad;
operatingState.sideslip_rad = sideslip_rad;
operatingState.bodyAttitude_rad = bodyAttitude_rad;
operatingState.dynamicPressure_Pa = 0.5 * cfg.flight.density_kg_m3 * trueAirspeed_mps ^ 2;
operatingState.airVelocityInertial_mps = airVelocityInertial_mps;
operatingState.airVelocityBody_mps = airVelocityBody_mps;
operatingState.airVelocityShaft_mps = airVelocityShaft_mps;
operatingState.inPlaneVelocityShaft_mps = inPlaneVelocityShaft_mps;
operatingState.diskPlaneSpeed_mps = diskPlaneSpeed_mps;
operatingState.shaftAxisSpeed_mps = shaftAxisSpeed_mps;
operatingState.advanceRatio = diskPlaneSpeed_mps / max(omegaR_mps, eps);
operatingState.inflowRatio = shaftAxisSpeed_mps / max(omegaR_mps, eps);
operatingState.inducedVelocity_mps = inducedVelocity_mps;
operatingState.regimeWeights = regimeWeights;
operatingState.frames = vehicleModel.frames;
operatingState.transforms.R_BI = R_BI;
operatingState.transforms.R_IB = R_IB;
operatingState.transforms.R_SB = R_SB;
operatingState.transforms.R_BS = R_BS;
operatingState.transforms.R_SI = R_SI;
operatingState.transforms.R_IS = R_IS;
operatingState.transforms.R_HS_reference = R_HS_reference;
operatingState.transforms.R_SH_reference = R_SH_reference;
operatingState.transforms.R_LS_reference = R_LS_reference;
operatingState.transforms.R_SL_reference = R_SL_reference;
operatingState.transforms.RotationAboutZ = "Use rotz(-psi) from S to H at arbitrary azimuth psi.";
operatingState.hubReferenceAzimuth_rad = referenceAzimuth_rad;
operatingState.bladeAzimuthOffsets_rad = bladeAzimuthOffsets_rad;
operatingState.kinematicConventions.bodyFrame = "B is FRD: x_B forward, y_B right, z_B down";
operatingState.kinematicConventions.shaftFrame = ...
    "S is shaft-fixed non-rotating: +z_S downstream, +x_S is +x_B projected into the rotor disk plane, +y_S = z_S x x_S";
operatingState.kinematicConventions.hubFrame = ...
    "H is obtained by rotating the S basis about +z_S by azimuth psi";
operatingState.kinematicConventions.bladeLocalFrame = ...
    "L_b uses e_r root-to-tip, e_c leading-edge-to-trailing-edge, e_n = e_r x e_c";
operatingState.kinematicConventions.azimuthDefinition = ...
    "psi = 0 at reference blade on +x_S; positive psi is right-hand positive about +z_S from +x_S toward +y_S";
operatingState.kinematicConventions.rotorDir = rotorDir;
operatingState.kinematicConventions.rotorDirDefinition = ...
    "rotorDir = +1 means physical rotation follows +psi; rotorDir = -1 means physical rotation opposes +psi";
operatingState.kinematicConventions.psiTimeLaw = "psi(t) = psi0 + rotorDir * Omega * t";
operatingState.kinematicConventions.periodicPitchLaw = ...
    "theta(psi) = theta0 + theta_long*cos(psi) + theta_lat*sin(psi)";
operatingState.kinematicConventions.periodicPitchDefinitions = [
    "theta0 = collective"
    "theta_long > 0 increases pitch at psi = 0, i.e. blade at +x_S"
    "theta_lat > 0 increases pitch at psi = 90 deg, i.e. blade at +y_S"
    ];
operatingState.kinematicConventions.rootRotationSigns = [
    "flap positive: blade tip moves toward +z_S"
    "lag positive: blade tip moves toward +e_psi"
    "torsion positive: increases local pitch angle"
    ];
operatingState.kinematicConventions.referenceBladeIndex = vehicleModel.rotor.referenceBladeIndex;
operatingState.kinematicConventions.referenceAzimuth_rad = referenceAzimuth_rad;
operatingState.kinematicConventions.referenceAzimuth_deg = rad2deg(referenceAzimuth_rad);
operatingState.notes = [
    "Rotor tilt is treated as a fixed input in this first-version framework."
    "The body and shaft frame conventions are frozen for downstream loads, trim, and harmonic outputs."
    "Hub frame H remains available only as a rotating debug frame. Final default load outputs are in shaft-fixed frame S."
    ];
end

function R_SB = local_body_to_shaft_rotation(tilt_rad, shaftAngle_rad)
%LOCAL_BODY_TO_SHAFT_ROTATION Approximate body-to-shaft rotation matrix.
% Inputs:
%   tilt_rad [scalar] Rotor tilt in [rad]. 90 deg corresponds to helicopter mode.
%   shaftAngle_rad [scalar] Additional shaft mounting angle in [rad].
% Outputs:
%   R_SB [3x3] Rotation from body frame B to shaft frame S.
%
% Convention:
%   +z_S points from the hub toward downstream/wake. +x_S is the projection
%   of +x_B onto the rotor disk plane. When this projection becomes
%   degenerate, the implementation falls back to a convenient in-plane axis
%   placeholder while preserving a right-handed S frame.

effectiveTilt_rad = tilt_rad + shaftAngle_rad;
zS_in_B = [-cos(effectiveTilt_rad); 0.0; sin(effectiveTilt_rad)];
xB = [1.0; 0.0; 0.0];

xS_in_B = xB - dot(xB, zS_in_B) * zS_in_B;
if norm(xS_in_B) < 1.0e-10
    xS_in_B = [0.0; 0.0; 1.0];
end
xS_in_B = xS_in_B / max(norm(xS_in_B), eps);
yS_in_B = cross(zS_in_B, xS_in_B);
yS_in_B = yS_in_B / max(norm(yS_in_B), eps);

R_SB = [
    xS_in_B.'
    yS_in_B.'
    zS_in_B.'
    ];
end

function inducedVelocity_mps = local_induced_velocity(cfg, trueAirspeed_mps, tilt_rad)
%LOCAL_INDUCED_VELOCITY Return a scalar uniform induced velocity placeholder.
% Units:
%   inducedVelocity_mps is in [m/s] and positive along downstream +z_S.

speedBlend = min(max(trueAirspeed_mps / 80.0, 0.0), 1.0);
tiltBlend = min(max((pi / 2.0 - tilt_rad) / (pi / 2.0), 0.0), 1.0);

hoverInduced_mps = cfg.aero.uniformInducedVelocity_mps;
transitionInduced_mps = cfg.aero.transitionInducedVelocity_mps;
cruiseInduced_mps = cfg.aero.cruiseInducedVelocity_mps;

inducedVelocity_mps = ...
    (1.0 - speedBlend) * ((1.0 - tiltBlend) * hoverInduced_mps + tiltBlend * transitionInduced_mps) ...
    + speedBlend * cruiseInduced_mps;
end

function regimeWeights = local_regime_weights(requestedRegime, trueAirspeed_mps, rotorTilt_deg)
%LOCAL_REGIME_WEIGHTS Return smooth regime blend weights.

hoverScore = max(0.0, 1.0 - trueAirspeed_mps / 25.0) * max(0.0, min((rotorTilt_deg - 60.0) / 30.0, 1.0));
helicopterForwardScore = max(0.0, min(trueAirspeed_mps / 45.0, 1.0)) * max(0.0, min((rotorTilt_deg - 35.0) / 40.0, 1.0));
airplaneScore = max(0.0, min((trueAirspeed_mps - 35.0) / 40.0, 1.0)) * max(0.0, min((25.0 - rotorTilt_deg) / 25.0, 1.0));
transitionScore = max(0.0, 1.0 - max([hoverScore, helicopterForwardScore, airplaneScore]));

regimeWeights.hover = hoverScore;
regimeWeights.lowSpeed = helicopterForwardScore;
regimeWeights.cruise = airplaneScore;
regimeWeights.transition = transitionScore;

explicitRegime = lower(char(requestedRegime));
switch explicitRegime
    case 'hover'
        regimeWeights.hover = max(regimeWeights.hover, 1.0);
    case {'low_speed_forward_flight', 'low_speed_helicopter_mode_forward_flight'}
        regimeWeights.lowSpeed = max(regimeWeights.lowSpeed, 1.0);
    case {'wing_borne_cruise', 'airplane_forward_flight', 'airplane_mode_forward_flight'}
        regimeWeights.cruise = max(regimeWeights.cruise, 1.0);
    case 'transition'
        regimeWeights.transition = max(regimeWeights.transition, 1.0);
end

weightVector = [regimeWeights.hover, regimeWeights.lowSpeed, regimeWeights.cruise, regimeWeights.transition];
weightVector = weightVector / max(sum(weightVector), eps);
regimeWeights.hover = weightVector(1);
regimeWeights.lowSpeed = weightVector(2);
regimeWeights.cruise = weightVector(3);
regimeWeights.transition = weightVector(4);
end

function resolvedRegime = local_resolve_regime(requestedRegime, regimeWeights)
%LOCAL_RESOLVE_REGIME Resolve a supported regime label.

explicitRegime = lower(char(requestedRegime));
switch explicitRegime
    case 'hover'
        resolvedRegime = 'hover';
        return;
    case {'low_speed_forward_flight', 'low_speed_helicopter_mode_forward_flight'}
        resolvedRegime = 'low_speed_forward_flight';
        return;
    case {'wing_borne_cruise', 'airplane_forward_flight', 'airplane_mode_forward_flight'}
        resolvedRegime = 'airplane_forward_flight';
        return;
    case 'transition'
        resolvedRegime = 'transition';
        return;
end

[~, maxIndex] = max([regimeWeights.hover, regimeWeights.lowSpeed, regimeWeights.cruise, regimeWeights.transition]);
resolvedLabels = {'hover', 'low_speed_forward_flight', 'airplane_forward_flight', 'transition'};
resolvedRegime = resolvedLabels{maxIndex};
end

function R_LS = local_blade_from_shaft_rotation(bladeAzimuth_rad)
%LOCAL_BLADE_FROM_SHAFT_ROTATION Build the blade-local frame from shaft frame.
% Outputs:
%   R_LS [3x3] Rotation from shaft coordinates to blade-local coordinates.
%
% Convention:
%   e_r is root-to-tip, e_c is the zero-pitch leading-edge-to-trailing-edge
%   direction aligned with +e_psi in this first-version framework, and
%   e_n = e_r x e_c = +z_S.

e_r = [cos(bladeAzimuth_rad); sin(bladeAzimuth_rad); 0.0];
e_c = [-sin(bladeAzimuth_rad); cos(bladeAzimuth_rad); 0.0];
e_n = cross(e_r, e_c);

R_LS = [
    e_r.'
    e_c.'
    e_n.'
    ];
end

function rotorDir = local_resolve_rotor_dir(rotorConfig)
%LOCAL_RESOLVE_ROTOR_DIR Resolve rotorDir while preserving legacy compatibility.
% Outputs:
%   rotorDir [scalar] +1 when physical rotation follows +psi and -1 when
%       physical rotation opposes +psi.

if isfield(rotorConfig, "rotorDir") && ~isempty(rotorConfig.rotorDir)
    rotorDir = sign(rotorConfig.rotorDir);
    if rotorDir == 0
        rotorDir = 1.0;
    end
    return;
end

rotationSenseLower = lower(char(rotorConfig.rotationSense));
if contains(rotationSenseLower, 'cw')
    rotorDir = -1.0;
else
    rotorDir = 1.0;
end
end

function Rx = local_rotx(angle_rad)
%LOCAL_ROTX Rotation about x.
Rx = [
    1.0, 0.0, 0.0
    0.0, cos(angle_rad), -sin(angle_rad)
    0.0, sin(angle_rad), cos(angle_rad)
    ];
end

function Ry = local_roty(angle_rad)
%LOCAL_ROTY Rotation about y.
Ry = [
    cos(angle_rad), 0.0, sin(angle_rad)
    0.0, 1.0, 0.0
    -sin(angle_rad), 0.0, cos(angle_rad)
    ];
end

function Rz = local_rotz(angle_rad)
%LOCAL_ROTZ Rotation about z.
Rz = [
    cos(angle_rad), -sin(angle_rad), 0.0
    sin(angle_rad), cos(angle_rad), 0.0
    0.0, 0.0, 1.0
    ];
end
