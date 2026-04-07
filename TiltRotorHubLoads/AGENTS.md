# AGENTS.md

This repository hosts a first-pass MATLAB workflow for tiltrotor hub six-component load prediction.

## Mission

Build a maintainable analysis skeleton for:

- Tiltrotor hub six-component loads `[Fx; Fy; Fz; Mx; My; Mz]`
- Harmonic output from `0P` to `6P`
- Rotor blades without independent flap or lag hinges
- Root elastic bearing modeled as equivalent `3x3` stiffness and `3x3` damping matrices
- Blade modal method + time-domain periodic response + automatic trim + harmonic decomposition
- Hover, low-speed forward flight, wing-borne cruise, and transition
- Control inputs: collective, lateral cyclic, longitudinal cyclic

## Working Rules

- Keep the first version interface-driven. Prefer placeholders and TODOs over fake fidelity.
- Preserve the canonical load order `[Fx; Fy; Fz; Mx; My; Mz]`.
- Use SI units everywhere.
- Every MATLAB function must include:
  - purpose
  - inputs
  - outputs
  - units
- Keep `run_case` as the no-trim entry point.
- Keep `run_trim_case` as the trimmed-case entry point.
- Do not hard-code detailed aerodynamics or structural constants unless clearly marked as placeholders.
- When extending the model, update `README.md` and `docs/software_architecture.md` together.

## Directory Responsibilities

- `main`: user-facing entry points and path setup
- `config`: case setup and default parameters
- `model`: vehicle, rotor, blade, and reduced-order model assembly
- `kinematics`: flight condition and rotor orientation kinematics
- `aero`: placeholder aerodynamic forcing interfaces
- `structures`: root joint and structural load interfaces
- `trim`: automatic trim loop and control update logic
- `solver`: periodic response solver
- `loads`: hub load assembly
- `post`: harmonic extraction and reporting
- `tests`: smoke tests and regression tests
- `docs`: architecture and design notes
- `data`: case input, identified parameters, and saved outputs

## Immediate TODOs

- Replace placeholder modal parameters with identified blade mode data.
- Replace placeholder root stiffness and damping matrices with test-backed values.
- Introduce rotor-by-rotor bookkeeping for multi-rotor asymmetry.
- Add validation cases for hover and low-speed forward flight.
