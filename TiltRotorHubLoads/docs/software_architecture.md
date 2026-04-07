# Software Architecture

## Objective

Provide a maintainable MATLAB architecture for first-pass tiltrotor hub six-component load prediction with:

- blade modal dynamics
- time-domain periodic response
- automatic trim
- harmonic decomposition from `0P` to `6P`

The architecture intentionally separates data definition, reduced-order model assembly, solver orchestration, load extraction, and post-processing.

## Design Principles

- Stable interfaces before detailed physics
- Explicit units and load conventions
- Replaceable module boundaries
- Testable end-to-end workflow from configuration to harmonics

## Top-Level Flow

```text
default_config
  -> build_vehicle_model
  -> compute_operating_state
  -> run_periodic_response
  -> extract_hub_loads
  -> compute_harmonics
  -> format_results_summary
```

Trimmed execution uses:

```text
run_trim_case
  -> solve_trim_controls
    -> run_case (silent inner evaluations)
```

## Module Responsibilities

### main

- `run_case.m`
  - resolve configuration
  - build model
  - run periodic solver
  - assemble hub loads
  - compute harmonics
- `run_trim_case.m`
  - execute outer-loop trim
  - return trimmed configuration plus final case results
- `setup_project_paths.m`
  - add project folders to the MATLAB path

### config

- `default_config.m`
  - single source of default parameters
  - defines flight condition, rotor setup, root-joint matrices, trim targets, and solver options

### model

- `build_vehicle_model.m`
  - assemble reduced-order placeholder couplings
- `build_blade_modal_model.m`
  - construct the blade modal representation used by the solver

### kinematics

- `compute_operating_state.m`
  - derive rotor tilt, advance ratio, inflow ratio, regime blending weights, and frozen frame conventions for `B`, `S`, `H`, and `L_b`

### aero

- `compute_aero_loads.m`
  - return placeholder generalized aerodynamic moments as functions of controls, flight state, azimuth, and modal state

### structures

- `compute_root_joint_loads.m`
  - convert modal motion to root-joint rotations and equivalent elastic moments

### solver

- `run_periodic_response.m`
  - integrate reduced-order modal states over rotor azimuth and seek a repeatable periodic response

### loads

- `extract_hub_loads.m`
  - combine control, aerodynamic, modal, and root-joint contributions into hub six-component loads
  - return the final default load vector in shaft-fixed non-rotating frame `S`
  - retain hub rotating frame `H` only as a debug/compatibility output

### trim

- `solve_trim_controls.m`
  - outer loop on collective, lateral cyclic, and longitudinal cyclic
  - targets the `0P` values of `Fz`, `Mx`, and `My`

### post

- `compute_harmonics.m`
  - compute `0P` to `6P` coefficients, amplitudes, and phases
- `format_results_summary.m`
  - produce human-readable console summary

### tests

- `smoke_test_default_case.m`
  - validate that the end-to-end skeleton runs and returns harmonics

## Core Data Contracts

### Configuration

`cfg` is the main input structure. Important sections:

- `cfg.case`
- `cfg.flight`
- `cfg.rotor`
- `cfg.controls`
- `cfg.blade`
- `cfg.rootJoint`
- `cfg.solver`
- `cfg.trim`
- `cfg.loads`
- `cfg.output`

### Modal State

The periodic solver tracks:

- `q_rad`
- `qd_rad_s`
- `qdd_rad_s2`

These are first-pass generalized modal coordinates expressed in rad-equivalent units for interface consistency.

### Hub Load Vector

Canonical order:

```text
[Fx; Fy; Fz; Mx; My; Mz]
```

Units:

- `Fx`, `Fy`, `Fz` in `N`
- `Mx`, `My`, `Mz` in `N*m`

Reference frame:

- final default hub-load output is in shaft-fixed non-rotating frame `S`
- engineering thrust is defined as `thrust = -Fz_S`
- hub rotating frame `H` may be stored for debug, but it is not the default final output

### Harmonics

For each component and each order `n = 0..6`, store:

- cosine coefficient
- sine coefficient
- amplitude
- phase

Phase convention:

```text
x(psi) = 0P + A_n * cos(n * psi - phase_n)
```

Azimuth convention:

```text
psi = 0 at the reference blade on +x_S
positive psi is right-hand positive about +z_S from +x_S toward +y_S
psi(t) = psi0 + rotorDir * Omega * t
```

## First-Version Simplifications

- aerodynamic forcing is placeholder-level and should be replaced
- reduced-order couplings are representative, not identified
- the root joint is represented only by equivalent linear stiffness and damping matrices
- the trim sensitivity matrix is user-configurable and currently placeholder
- the solver integrates one reduced-order rotor model, not a full airframe-rotor coupled simulation

## Extension Path

1. Replace placeholder aerodynamic forcing with blade-element or lifting-line generalized loads.
2. Introduce identified mode shapes, frequencies, damping, and mode participation factors.
3. Add rotor-by-rotor bookkeeping and nacelle/wing coupling.
4. Extend trim objectives for full vehicle force and moment balance where the control set allows it.
5. Add validation datasets and regression tolerances under `tests` and `data`.
