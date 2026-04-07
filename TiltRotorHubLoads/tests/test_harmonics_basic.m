function test_harmonics_basic()
%TEST_HARMONICS_BASIC Verify least-squares harmonic fitting on synthetic data.
% Inputs:
%   None.
% Outputs:
%   None. Raises an assertion error on failure.
% Units:
%   Synthetic loads use [N] for force components and [N*m] for moments.

setup_project_paths();

cfg = default_config();
cfg.rotor.harmonicOrders = 0:6;

nSamples = 72;
azimuth_rad = linspace(0.0, 2.0 * pi, nSamples + 1).';
azimuth_rad(end) = [];

loads_N_Nm = zeros(6, nSamples);
loads_N_Nm(1, :) = 10.0 + 2.5 * cos(azimuth_rad).' - 1.0 * sin(azimuth_rad).' + 0.5 * cos(2.0 * azimuth_rad).';
loads_N_Nm(2, :) = -4.0 + 1.1 * sin(3.0 * azimuth_rad).';
loads_N_Nm(3, :) = -100.0 + 8.0 * cos(4.0 * azimuth_rad).' + 3.0 * sin(6.0 * azimuth_rad).';
loads_N_Nm(4, :) = 6.0 + 0.7 * cos(5.0 * azimuth_rad).';
loads_N_Nm(5, :) = -2.0 + 1.4 * sin(2.0 * azimuth_rad).';
loads_N_Nm(6, :) = 1.5;

loadHistory.azimuth_rad = azimuth_rad.';
loadHistory.loads_N_Nm = loads_N_Nm;
loadHistory.componentOrder = {"Fx", "Fy", "Fz", "Mx", "My", "Mz"};

harmonics = compute_harmonics(cfg, loadHistory);

assert(abs(harmonics.meanValues(1) - 10.0) < 1.0e-10, "Fx mean mismatch.");
assert(abs(harmonics.cosineCoefficients(1, 2) - 2.5) < 1.0e-10, "Fx 1P cosine mismatch.");
assert(abs(harmonics.sineCoefficients(1, 2) + 1.0) < 1.0e-10, "Fx 1P sine mismatch.");
assert(abs(harmonics.cosineCoefficients(1, 3) - 0.5) < 1.0e-10, "Fx 2P cosine mismatch.");
assert(abs(harmonics.sineCoefficients(2, 4) - 1.1) < 1.0e-10, "Fy 3P sine mismatch.");
assert(abs(harmonics.cosineCoefficients(3, 5) - 8.0) < 1.0e-10, "Fz 4P cosine mismatch.");
assert(abs(harmonics.sineCoefficients(3, 7) - 3.0) < 1.0e-10, "Fz 6P sine mismatch.");
assert(isfield(harmonics.byComponent, "Fz"), "Harmonics by-component struct is missing Fz.");

disp("test_harmonics_basic passed.");
end
