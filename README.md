
# TiltRotorHubLoads

MATLAB first-version framework for tiltrotor hub six-component load prediction and `0P` to `6P` harmonic extraction.

## What This Version Is

This repository now contains a runnable first-version workflow for:

- blade modal reduced-order dynamics
- equivalent elastic-bearing root compliance using `K_root(3x3)` and `C_root(3x3)`
- quasi-steady blade-element aerodynamic loads
- time-domain multi-revolution periodic response
- automatic trim on:
  - collective
  - lateral cyclic
  - longitudinal cyclic
- six-component hub load assembly
- least-squares harmonic fitting from `0P` to `6P`

## What This Version Is Not

The current output is appropriate for:

- software framework integration
- interface debugging
- solver chaining
- data-structure validation
- regression-test scaffolding

The current output is **not** appropriate for:

- engineering quantitative load prediction
- certification analysis
- stress sizing
- fatigue sizing
- flight-envelope load clearance

Reasons:

- modal properties are still placeholders
- blade geometry is still placeholder-level
- airfoil data is simplified to a linear lift model plus quadratic drag polar
- induced velocity is a simple placeholder, not BEMT or dynamic inflow
- no validated rotor/wing/nacelle/body coupling is included yet

## Folder Layout

- `main`: main entry points
- `config`: default case definition
- `model`: blade and vehicle reduced-order assembly
- `kinematics`: operating-condition and frame bookkeeping
- `aero`: quasi-steady blade-element loads
- `structures`: root elastic-bearing loads
- `trim`: automatic trim loop
- `solver`: time-domain multi-revolution periodic solver
- `loads`: hub six-component load assembly
- `post`: harmonic fitting and summaries
- `tests`: smoke and baseline tests
- `docs`: architecture and input-data templates
- `data`: case data and saved results

## Baseline Run

Open MATLAB in the project root and run:

```matlab
addpath("main");
results = run_case();
trimResults = run_trim_case();
```

Run the current baseline test set:

```matlab
addpath("main");
addpath("tests");
test_convention_freeze;
test_harmonics_basic;
test_run_case_baseline;
test_trim_basic;
smoke_test_default_case;
```

## Current Main Flow

`run_case`

-> `default_config`

-> `build_vehicle_model`

-> `compute_operating_state`

-> `run_periodic_response`

-> `extract_hub_loads`

-> `compute_harmonics`

`run_trim_case`

-> `solve_trim_controls`

-> repeated `run_case` inner evaluations

## Frozen Conventions

- Hub load order is always `[Fx; Fy; Fz; Mx; My; Mz]`.
- Body frame `B` uses FRD:
  - `x_B` forward
  - `y_B` right
  - `z_B` down
- Shaft frame `S` is the default final output frame:
  - non-rotating
  - origin at hub center
  - `+z_S` points toward downstream/wake
  - `+x_S` is the projection of `+x_B` into the rotor disk plane
  - `+y_S = z_S x x_S`
- Hub frame `H` is a rotating debug frame only, retained for compatibility fields.
- Blade local frame `L_b` uses:
  - `e_r` root-to-tip
  - `e_c` leading-edge-to-trailing-edge
  - `e_n = e_r x e_c`
- Azimuth is frozen as:
  - `psi = 0` when the reference blade lies on `+x_S`
  - positive `psi` is right-hand positive about `+z_S` from `+x_S` toward `+y_S`
  - `psi(t) = psi0 + rotorDir * Omega * t`
- Rotor direction is separated from azimuth definition:
  - `rotorDir = +1` means physical rotation follows `+psi`
  - `rotorDir = -1` means physical rotation opposes `+psi`
- Cyclic pitch is frozen as:
  - `theta(psi) = theta0 + theta_long*cos(psi) + theta_lat*sin(psi)`
  - `theta0 = collective`
  - `theta_long > 0` increases pitch at `psi = 0`
  - `theta_lat > 0` increases pitch at `psi = 90 deg`
- Engineering thrust is defined as `thrust = -Fz_S`.
- Forces use `N`.
- Moments use `N*m`.
- Configuration angles use `deg`.
- Internal dynamic calculations use `rad`.
- Harmonics use the phase convention:
  `x(psi) = mean + A_n * cos(n * psi - phase_n)`

## Current Placeholder Boundaries

Still placeholder:

- blade modal properties
- blade mode shapes
- root elastic-bearing identified matrices
- airfoil tables
- induced-velocity model
- analytic trim sensitivities
- body-frame load transformation

Implemented and runnable:

- full end-to-end run chain
- automatic trim loop with finite-difference Jacobian
- least-squares harmonic fitting
- baseline tests

## Real Data Needed Next

See [docs/input_data_template.md](docs/input_data_template.md) for the required real-input format.
