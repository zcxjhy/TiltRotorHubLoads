function harmonics = compute_harmonics(cfg, loadHistory)
%COMPUTE_HARMONICS Fit 0P to 6P harmonics using least squares in azimuth.
% Inputs:
%   cfg [struct] Full analysis configuration. Harmonic orders are read from
%       cfg.rotor.harmonicOrders.
%   loadHistory [struct] Hub-load history from extract_hub_loads().
%       .loads_N_Nm [matrix] Six-component load history in [N; N; N; N*m; N*m; N*m]
%       .azimuth_rad [vector] Azimuth samples in [rad], where psi is measured
%           about +z_S from +x_S toward +y_S
% Outputs:
%   harmonics [struct] Harmonic decomposition results.
%       .meanValues [6x1] Mean (0P) values in the native component units
%       .cosineCoefficients [6xN] Cosine coefficients for each order
%       .sineCoefficients [6xN] Sine coefficients for each order
%       .amplitudes [6xN] Harmonic amplitudes for each order
%       .phases_rad [6xN] Harmonic phases in [rad]
%       .phases_deg [6xN] Harmonic phases in [deg]
%
% Phase convention:
%   For each component x and order n >= 1,
%       x(psi) = mean + A_n * cos(n * psi - phase_n)
%   where
%       A_n = sqrt(a_n^2 + b_n^2)
%       phase_n = atan2(b_n, a_n)
%   and a_n, b_n are the fitted cosine and sine coefficients.
%
% Load-frame convention:
%   The default final loads are fit in shaft-fixed non-rotating frame S.
%   If a debug H-frame history is passed in the future, the caller must
%   state that explicitly before comparing harmonic results.

orders = cfg.rotor.harmonicOrders(:).';
azimuth_rad = loadHistory.azimuth_rad(:);
loads_N_Nm = loadHistory.loads_N_Nm.';
nSamples = size(loads_N_Nm, 1);
nComponents = size(loads_N_Nm, 2);
nOrders = numel(orders);

if nSamples ~= numel(azimuth_rad)
    error("Azimuth sample count does not match load-history length.");
end

[designMatrix, coefficientMetadata] = local_build_design_matrix(azimuth_rad, orders);
coefficientMatrix = designMatrix \ loads_N_Nm;
fittedLoads = designMatrix * coefficientMatrix;
fitResiduals = loads_N_Nm - fittedLoads;
rmsResiduals = sqrt(mean(fitResiduals .^ 2, 1)).';

meanValues = zeros(nComponents, 1);
cosineCoefficients = zeros(nComponents, nOrders);
sineCoefficients = zeros(nComponents, nOrders);
amplitudes = zeros(nComponents, nOrders);
phases_rad = zeros(nComponents, nOrders);
phases_deg = zeros(nComponents, nOrders);

meanValues(:) = coefficientMatrix(1, :).';
cosineCoefficients(:, 1) = meanValues;
amplitudes(:, 1) = abs(meanValues);

for orderIndex = 2:nOrders
    harmonicOrder = orders(orderIndex);
    cosineRow = coefficientMetadata.cosineRow(orderIndex);
    sineRow = coefficientMetadata.sineRow(orderIndex);

    a_n = coefficientMatrix(cosineRow, :).';
    b_n = coefficientMatrix(sineRow, :).';

    cosineCoefficients(:, orderIndex) = a_n;
    sineCoefficients(:, orderIndex) = b_n;
    amplitudes(:, orderIndex) = hypot(a_n, b_n);
    phases_rad(:, orderIndex) = atan2(b_n, a_n);
    phases_deg(:, orderIndex) = rad2deg(phases_rad(:, orderIndex));
end

harmonics.method = "least_squares_azimuth_fit";
harmonics.phaseConvention = "x(psi) = mean + A_n*cos(n*psi - phase_n)";
harmonics.phaseUnits = "rad";
harmonics.azimuthConvention = cfg.rotor.psiConvention;
if isfield(loadHistory, "referenceFrame")
    harmonics.referenceFrame = loadHistory.referenceFrame;
else
    harmonics.referenceFrame = cfg.loads.referenceFrame;
end
harmonics.orders = orders;
harmonics.componentOrder = loadHistory.componentOrder;
harmonics.sampleAzimuth_rad = azimuth_rad;
harmonics.designMatrix = designMatrix;
harmonics.meanValues = meanValues;
harmonics.dcValues = meanValues;
harmonics.cosineCoefficients = cosineCoefficients;
harmonics.sineCoefficients = sineCoefficients;
harmonics.amplitudes = amplitudes;
harmonics.phases_rad = phases_rad;
harmonics.phases_deg = phases_deg;
harmonics.fittedLoads_N_Nm = fittedLoads.';
harmonics.fitResiduals_N_Nm = fitResiduals.';
harmonics.fitRmsResiduals = rmsResiduals;

harmonics.components = repmat(struct( ...
    "label", "", ...
    "mean", 0.0, ...
    "orders", orders, ...
    "cosineCoefficients", [], ...
    "sineCoefficients", [], ...
    "amplitudes", [], ...
    "phases_rad", [], ...
    "phases_deg", [], ...
    "fitRmsResidual", 0.0), nComponents, 1);

harmonics.byComponent = struct();
for componentIndex = 1:nComponents
    label = char(loadHistory.componentOrder{componentIndex});
    componentData.label = label;
    componentData.mean = meanValues(componentIndex);
    componentData.orders = orders;
    componentData.cosineCoefficients = cosineCoefficients(componentIndex, :);
    componentData.sineCoefficients = sineCoefficients(componentIndex, :);
    componentData.amplitudes = amplitudes(componentIndex, :);
    componentData.phases_rad = phases_rad(componentIndex, :);
    componentData.phases_deg = phases_deg(componentIndex, :);
    componentData.fitRmsResidual = rmsResiduals(componentIndex);

    harmonics.components(componentIndex) = componentData;
    harmonics.byComponent.(label) = componentData;
end
end

function [designMatrix, metadata] = local_build_design_matrix(azimuth_rad, orders)
%LOCAL_BUILD_DESIGN_MATRIX Build the least-squares harmonic basis matrix.
% Inputs:
%   azimuth_rad [Ns x 1] Sample azimuths in [rad]
%   orders [1 x N] Harmonic orders, expected to include 0
% Outputs:
%   designMatrix [Ns x (1+2*(N-1))] Basis matrix
%   metadata [struct] Row bookkeeping for cosine and sine terms

nSamples = numel(azimuth_rad);
nOrders = numel(orders);

if isempty(orders) || orders(1) ~= 0
    error("cfg.rotor.harmonicOrders must start with 0 for the mean term.");
end

designMatrix = ones(nSamples, 1 + 2 * (nOrders - 1));
metadata.cosineRow = nan(1, nOrders);
metadata.sineRow = nan(1, nOrders);
metadata.cosineRow(1) = 1;
metadata.sineRow(1) = 0;

columnIndex = 2;
for orderIndex = 2:nOrders
    harmonicOrder = orders(orderIndex);
    designMatrix(:, columnIndex) = cos(harmonicOrder * azimuth_rad);
    designMatrix(:, columnIndex + 1) = sin(harmonicOrder * azimuth_rad);
    metadata.cosineRow(orderIndex) = columnIndex;
    metadata.sineRow(orderIndex) = columnIndex + 1;
    columnIndex = columnIndex + 2;
end
end
