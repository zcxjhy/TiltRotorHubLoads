function bladeModalModel = build_blade_modal_model(cfg)
%BUILD_BLADE_MODAL_MODEL Assemble the first-version blade modal representation.
% Inputs:
%   cfg [struct] Analysis configuration. Uses blade modal data from cfg.blade.modal
%       and blade geometry from cfg.blade.geometry.
% Outputs:
%   bladeModalModel [struct] Blade modal model for all blades.
%       .perBlade.generalizedCoordinateDefinition [struct array] Generalized
%           coordinate definition for one blade.
%       .perBlade.modalMassMatrix_kg_m2 [4x4] Per-blade modal mass matrix [kg*m^2].
%       .perBlade.modalDampingMatrix_Nms_rad [4x4] Per-blade modal damping matrix [N*m*s/rad].
%       .perBlade.modalStiffnessMatrix_Nm_rad [4x4] Per-blade modal stiffness matrix [N*m/rad].
%       .perBlade.modeMetadata [struct array] Mode metadata including family,
%           natural frequency, damping ratio, and positive-direction convention.
%       .M_kg_m2 [Nstate x Nstate] Full-rotor mass matrix [kg*m^2].
%       .C_Nms_rad [Nstate x Nstate] Full-rotor damping matrix [N*m*s/rad].
%       .K_Nm_rad [Nstate x Nstate] Full-rotor stiffness matrix [N*m/rad].
%
% Assumptions:
%   - four generalized coordinates per blade in the fixed order:
%       flap1, flap2, lag1, torsion1
%   - no ideal flap hinge
%   - no ideal lag hinge
%   - if no identified modal shapes are available, normalized polynomial
%     placeholder shapes are used and clearly tagged below

numBlades = cfg.rotor.numBlades;
radialStations_m = cfg.blade.geometry.radialStations_m(:);
normalizedRadius = cfg.blade.geometry.normalizedRadius(:);

[modeNames, coordinateFamilies] = local_resolve_mode_order(cfg);
nModesPerBlade = numel(modeNames);
generalizedInertia_kg_m2 = cfg.blade.modal.generalizedInertia_kg_m2(:);
naturalFrequencies_rad_s = cfg.blade.modal.naturalFrequencies_rad_s(:);
dampingRatios = cfg.blade.modal.dampingRatios(:);
rootRotationMap_rad_per_rad = cfg.blade.modal.rootRotationMap_rad_per_rad;

local_validate_modal_inputs(nModesPerBlade, generalizedInertia_kg_m2, naturalFrequencies_rad_s, ...
    dampingRatios, rootRotationMap_rad_per_rad);

modalAssumptions = local_build_modal_assumptions(radialStations_m, normalizedRadius, modeNames, coordinateFamilies);
sectionKinematics = local_build_mode_shapes(radialStations_m, normalizedRadius, modeNames, coordinateFamilies, modalAssumptions);

generalizedCoordinateDefinition = repmat(struct( ...
    "indexWithinBlade", 0, ...
    "name", "", ...
    "family", "", ...
    "units", "rad_equivalent", ...
    "positiveDirection", "", ...
    "description", "", ...
    "usesPlaceholderShape", true, ...
    "placeholderSource", ""), nModesPerBlade, 1);

modeMetadata = repmat(struct( ...
    "name", "", ...
    "family", "", ...
    "naturalFrequency_rad_s", 0.0, ...
    "naturalFrequency_Hz", 0.0, ...
    "dampingRatio", 0.0, ...
    "generalizedMass_kg_m2", 0.0, ...
    "shapeNormalization", "", ...
    "usesPlaceholderData", true, ...
    "notes", ""), nModesPerBlade, 1);

for modeIndex = 1:nModesPerBlade
    generalizedCoordinateDefinition(modeIndex).indexWithinBlade = modeIndex;
    generalizedCoordinateDefinition(modeIndex).name = modeNames(modeIndex);
    generalizedCoordinateDefinition(modeIndex).family = coordinateFamilies(modeIndex);
    generalizedCoordinateDefinition(modeIndex).positiveDirection = local_positive_direction(modeNames(modeIndex));
    generalizedCoordinateDefinition(modeIndex).description = local_mode_description(modeNames(modeIndex), coordinateFamilies(modeIndex));
    generalizedCoordinateDefinition(modeIndex).usesPlaceholderShape = true;
    generalizedCoordinateDefinition(modeIndex).placeholderSource = "Normalized polynomial mode-shape placeholder.";

    modeMetadata(modeIndex).name = modeNames(modeIndex);
    modeMetadata(modeIndex).family = coordinateFamilies(modeIndex);
    modeMetadata(modeIndex).naturalFrequency_rad_s = naturalFrequencies_rad_s(modeIndex);
    modeMetadata(modeIndex).naturalFrequency_Hz = naturalFrequencies_rad_s(modeIndex) / (2.0 * pi);
    modeMetadata(modeIndex).dampingRatio = dampingRatios(modeIndex);
    modeMetadata(modeIndex).generalizedMass_kg_m2 = generalizedInertia_kg_m2(modeIndex);
    modeMetadata(modeIndex).shapeNormalization = modalAssumptions.normalizationLabels(modeIndex);
    modeMetadata(modeIndex).usesPlaceholderData = true;
    modeMetadata(modeIndex).notes = modalAssumptions.notes(modeIndex);
end

modalMassMatrix_kg_m2 = diag(generalizedInertia_kg_m2);
modalDampingMatrix_Nms_rad = diag(2.0 .* dampingRatios .* naturalFrequencies_rad_s .* generalizedInertia_kg_m2);
modalStiffnessMatrix_Nm_rad = diag((naturalFrequencies_rad_s .^ 2) .* generalizedInertia_kg_m2);

perBlade.generalizedCoordinateDefinition = generalizedCoordinateDefinition;
perBlade.modeDefinitions = generalizedCoordinateDefinition;
perBlade.modeMetadata = modeMetadata;
perBlade.modalMassMatrix_kg_m2 = modalMassMatrix_kg_m2;
perBlade.modalDampingMatrix_Nms_rad = modalDampingMatrix_Nms_rad;
perBlade.modalStiffnessMatrix_Nm_rad = modalStiffnessMatrix_Nm_rad;
perBlade.M_kg_m2 = modalMassMatrix_kg_m2;
perBlade.C_Nms_rad = modalDampingMatrix_Nms_rad;
perBlade.K_Nm_rad = modalStiffnessMatrix_Nm_rad;
perBlade.rootRotationMap_rad_per_rad = rootRotationMap_rad_per_rad;
perBlade.sectionKinematics = sectionKinematics;
perBlade.placeholderAssumptions = modalAssumptions;

fullMassMatrix_kg_m2 = kron(eye(numBlades), modalMassMatrix_kg_m2);
fullDampingMatrix_Nms_rad = kron(eye(numBlades), modalDampingMatrix_Nms_rad);
fullStiffnessMatrix_Nm_rad = kron(eye(numBlades), modalStiffnessMatrix_Nm_rad);

bladeModalModel.perBlade = perBlade;
bladeModalModel.modeNames = modeNames;
bladeModalModel.modeFamilies = coordinateFamilies;
bladeModalModel.modeMetadata = modeMetadata;
bladeModalModel.generalizedCoordinateDefinition = generalizedCoordinateDefinition;
bladeModalModel.nModesPerBlade = nModesPerBlade;
bladeModalModel.nBlades = numBlades;
bladeModalModel.nStates = numBlades * nModesPerBlade;
bladeModalModel.M_kg_m2 = fullMassMatrix_kg_m2;
bladeModalModel.C_Nms_rad = fullDampingMatrix_Nms_rad;
bladeModalModel.K_Nm_rad = fullStiffnessMatrix_Nm_rad;
bladeModalModel.stateVectorUnits = "rad_equivalent";
bladeModalModel.usesPlaceholderModalData = true;
bladeModalModel.placeholderAssumptions = modalAssumptions;
bladeModalModel.notes = "First-version blade modal framework with centralized placeholder modal assumptions.";

bladeModalModel.blades = repmat(struct( ...
    "bladeIndex", 0, ...
    "stateIndices", [], ...
    "generalizedCoordinates", generalizedCoordinateDefinition, ...
    "modeMetadata", modeMetadata, ...
    "modalMassMatrix_kg_m2", [], ...
    "modalDampingMatrix_Nms_rad", [], ...
    "modalStiffnessMatrix_Nm_rad", [], ...
    "rootRotationMap_rad_per_rad", []), numBlades, 1);

for bladeIndex = 1:numBlades
    stateIndices = (bladeIndex - 1) * nModesPerBlade + (1:nModesPerBlade);
    bladeModalModel.blades(bladeIndex).bladeIndex = bladeIndex;
    bladeModalModel.blades(bladeIndex).stateIndices = stateIndices;
    bladeModalModel.blades(bladeIndex).generalizedCoordinates = generalizedCoordinateDefinition;
    bladeModalModel.blades(bladeIndex).modeMetadata = modeMetadata;
    bladeModalModel.blades(bladeIndex).modalMassMatrix_kg_m2 = modalMassMatrix_kg_m2;
    bladeModalModel.blades(bladeIndex).modalDampingMatrix_Nms_rad = modalDampingMatrix_Nms_rad;
    bladeModalModel.blades(bladeIndex).modalStiffnessMatrix_Nm_rad = modalStiffnessMatrix_Nm_rad;
    bladeModalModel.blades(bladeIndex).rootRotationMap_rad_per_rad = rootRotationMap_rad_per_rad;
end
end

function [modeNames, coordinateFamilies] = local_resolve_mode_order(cfg)
%LOCAL_RESOLVE_MODE_ORDER Resolve the enforced first-version mode order.
% Units:
%   Not applicable.

defaultModeNames = string(["flap1"; "flap2"; "lag1"; "torsion1"]);
defaultFamilies = string(["flap"; "flap"; "lag"; "torsion"]);

if isfield(cfg.blade, "modal") && isfield(cfg.blade.modal, "modeNames") && ~isempty(cfg.blade.modal.modeNames)
    modeNames = string(cfg.blade.modal.modeNames(:));
else
    modeNames = defaultModeNames;
end

if isfield(cfg.blade.modal, "coordinateFamilies") && ~isempty(cfg.blade.modal.coordinateFamilies)
    coordinateFamilies = string(cfg.blade.modal.coordinateFamilies(:));
else
    coordinateFamilies = defaultFamilies;
end

if numel(modeNames) ~= 4 || numel(coordinateFamilies) ~= 4
    error("The first-version framework requires exactly four per-blade modal DOFs: flap1, flap2, lag1, torsion1.");
end
end

function local_validate_modal_inputs(nModesPerBlade, generalizedInertia_kg_m2, naturalFrequencies_rad_s, ...
    dampingRatios, rootRotationMap_rad_per_rad)
%LOCAL_VALIDATE_MODAL_INPUTS Validate modal arrays.

if numel(generalizedInertia_kg_m2) ~= nModesPerBlade || numel(naturalFrequencies_rad_s) ~= nModesPerBlade ...
        || numel(dampingRatios) ~= nModesPerBlade
    error("Modal parameter arrays must match the required %d per-blade modes.", nModesPerBlade);
end

if ~isequal(size(rootRotationMap_rad_per_rad), [3, nModesPerBlade])
    error("rootRotationMap_rad_per_rad must be of size 3x%d.", nModesPerBlade);
end
end

function modalAssumptions = local_build_modal_assumptions(radialStations_m, normalizedRadius, modeNames, coordinateFamilies)
%LOCAL_BUILD_MODAL_ASSUMPTIONS Centralize placeholder modal assumptions.
% Units:
%   Embedded in field names.

bladeSpan_m = max(radialStations_m) - min(radialStations_m);

modalAssumptions.modeNames = modeNames;
modalAssumptions.coordinateFamilies = coordinateFamilies;
modalAssumptions.usesPlaceholderShapes = true;
modalAssumptions.shapeFamily = "normalized_polynomial";
modalAssumptions.referenceBladeSpan_m = bladeSpan_m;
modalAssumptions.normalizationLabels = [
    "tip flap displacement scaled to O(0.1*span) per rad-equivalent"
    "second flap displacement scaled to O(0.05*span) per rad-equivalent"
    "tip lag displacement scaled to O(0.05*span) per rad-equivalent"
    "torsion scaled to O(1) rad/rad-equivalent"
    ];
modalAssumptions.notes = [
    "flap1 uses a monotonic cubic flap-like shape placeholder"
    "flap2 uses a higher-curvature flap-like shape placeholder"
    "lag1 uses a monotonic lag-bending shape placeholder"
    "torsion1 uses an increasing spanwise torsion shape placeholder"
    ];
modalAssumptions.normalizedRadius = normalizedRadius(:);
end

function sectionKinematics = local_build_mode_shapes(radialStations_m, normalizedRadius, modeNames, coordinateFamilies, modalAssumptions)
%LOCAL_BUILD_MODE_SHAPES Build placeholder modal shape fields.
% Outputs:
%   sectionKinematics [struct] Section-level placeholder kinematic shapes.

nStations = numel(radialStations_m);
nModes = numel(modeNames);
bladeSpan_m = modalAssumptions.referenceBladeSpan_m;

flapShape_m_per_rad = zeros(nStations, nModes);
lagShape_m_per_rad = zeros(nStations, nModes);
torsionShape_rad_per_rad = zeros(nStations, nModes);

for modeIndex = 1:nModes
    switch coordinateFamilies(modeIndex)
        case "flap"
            if modeNames(modeIndex) == "flap1"
                flapShape_m_per_rad(:, modeIndex) = 0.18 * bladeSpan_m * (normalizedRadius .^ 2) .* (2.0 - normalizedRadius);
            else
                flapShape_m_per_rad(:, modeIndex) = 0.10 * bladeSpan_m * (normalizedRadius .^ 3) .* (1.6 - normalizedRadius);
            end

        case "lag"
            lagShape_m_per_rad(:, modeIndex) = 0.07 * bladeSpan_m * (normalizedRadius .^ 2) .* (1.2 - 0.2 * normalizedRadius);

        case "torsion"
            torsionShape_rad_per_rad(:, modeIndex) = 0.25 + 0.75 * normalizedRadius;

        otherwise
            error("Unsupported modal family '%s'.", coordinateFamilies(modeIndex));
    end
end

sectionKinematics.radialStations_m = radialStations_m;
sectionKinematics.normalizedRadius = normalizedRadius;
sectionKinematics.flapShape_m_per_rad = flapShape_m_per_rad;
sectionKinematics.lagShape_m_per_rad = lagShape_m_per_rad;
sectionKinematics.torsionShape_rad_per_rad = torsionShape_rad_per_rad;
sectionKinematics.placeholderAssumptions = modalAssumptions;
sectionKinematics.notes = "Placeholder mode shapes are centralized here and should be replaced by identified or FE-reduced shapes.";
end

function positiveDirection = local_positive_direction(modeName)
%LOCAL_POSITIVE_DIRECTION Return the positive direction for each mode.

switch modeName
    case "flap1"
        positiveDirection = "positive flap1 increases out-of-plane upward blade deflection";
    case "flap2"
        positiveDirection = "positive flap2 increases higher-order out-of-plane upward blade deflection";
    case "lag1"
        positiveDirection = "positive lag1 advances the blade in the positive azimuth direction";
    case "torsion1"
        positiveDirection = "positive torsion1 increases local blade pitch / nose-up torsion";
    otherwise
        positiveDirection = "positive direction not defined";
end
end

function description = local_mode_description(modeName, family)
%LOCAL_MODE_DESCRIPTION Return a readable mode description.

switch family
    case "flap"
        description = sprintf("%s out-of-plane bending generalized coordinate.", modeName);
    case "lag"
        description = sprintf("%s in-plane lag bending generalized coordinate.", modeName);
    case "torsion"
        description = sprintf("%s torsional generalized coordinate.", modeName);
    otherwise
        description = sprintf("%s generalized coordinate.", modeName);
end
end
