# Input Data Template

This document defines the minimum real-input data needed to replace the current placeholder values.

## Important Status Note

Until the inputs below are filled with real, traceable data, the repository output is suitable only for:

- framework integration
- debugging
- interface testing
- solver and post-processing development

It is not suitable for:

- engineering quantitative load assessment
- design allowables
- certification
- stress or fatigue sizing

## Frozen Sign, Frame, and Phase Conventions

Real input data delivered to this project must follow these frozen conventions:

- Body frame `B` uses FRD:
  - `x_B` forward
  - `y_B` right
  - `z_B` down
- Shaft frame `S` is non-rotating:
  - origin at hub center
  - `+z_S` points toward downstream/wake
  - `+x_S` is the projection of `+x_B` into the rotor disk plane
  - `+y_S = z_S x x_S`
- Hub frame `H` rotates from `S` about `+z_S` by azimuth `psi`
- Blade local frame `L_b` uses:
  - `e_r` root-to-tip
  - `e_c` leading-edge-to-trailing-edge
  - `e_n = e_r x e_c`
- Azimuth is frozen as:
  - `psi = 0` at the reference blade on `+x_S`
  - positive `psi` follows the right-hand rule about `+z_S`
  - `psi(t) = psi0 + rotorDir * Omega * t`
- Rotor direction is provided separately:
  - `rotorDir = +1` means physical rotation follows `+psi`
  - `rotorDir = -1` means physical rotation opposes `+psi`
- Root rotation signs are frozen as:
  - flap positive: blade tip moves toward `+z_S`
  - lag positive: blade tip moves toward `+e_psi`
  - torsion positive: local pitch angle increases
- Cyclic pitch is frozen as:
  - `theta(psi) = theta0 + theta_long*cos(psi) + theta_lat*sin(psi)`
  - `theta0 = collective`
  - `theta_long > 0` increases pitch at `psi = 0`
  - `theta_lat > 0` increases pitch at `psi = 90 deg`
- Final default hub-load output is in frame `S`
- Engineering thrust is defined as `thrust = -Fz_S`

## 1. Blade Geometry Distribution

Recommended file format: MATLAB `.mat`, `.csv`, or `.xlsx`

Minimum fields:

| Field | Unit | Description |
|---|---:|---|
| `r_m` | m | Radial station from hub center |
| `eta` | - | Normalized radius `r/R` |
| `chord_m` | m | Local blade chord |
| `twist_deg` | deg | Local built-in twist |
| `pitch_axis_offset_c` | c | Pitch-axis position as fraction of chord |
| `elastic_axis_offset_c` | c | Elastic-axis position as fraction of chord |
| `mass_center_offset_c` | c | Mass-center position as fraction of chord |

TODO:

- add real baseline rotor blade planform
- add preprocessing script for direct import into `cfg.blade.geometry`

## 2. Blade Mass and Stiffness Distribution

Minimum fields:

| Field | Unit | Description |
|---|---:|---|
| `mass_per_length_kg_m` | kg/m | Spanwise mass distribution |
| `Iflap_kg_m` | kg*m | Flap inertia per unit span or equivalent |
| `Ilag_kg_m` | kg*m | Lag inertia per unit span or equivalent |
| `Itorsion_kg_m` | kg*m | Torsional inertia per unit span or equivalent |
| `EI_flap_Nm2` | N*m^2 | Flap bending stiffness |
| `EI_lag_Nm2` | N*m^2 | Lag bending stiffness |
| `GJ_Nm2` | N*m^2 | Torsional stiffness |

Minimum modal-identification outputs required by the current first-version solver:

| Field | Unit | Description |
|---|---:|---|
| `mode_names` | - | Expected at least `flap1`, `flap2`, `lag1`, `torsion1` |
| `generalized_mass_kg_m2` | kg*m^2 | Generalized mass for each mode |
| `natural_frequency_rad_s` | rad/s | Natural frequency for each mode |
| `damping_ratio` | - | Modal damping ratio |
| `mode_shape_flap_m_per_rad` | m/rad | Section flap shape for each mode |
| `mode_shape_lag_m_per_rad` | m/rad | Section lag shape for each mode |
| `mode_shape_torsion_rad_per_rad` | rad/rad | Section torsion shape for each mode |
| `root_rotation_map_rad_per_rad` | rad/rad | Map from modal coordinates to root flap/lag/torsion rotations |

## 3. Root Elastic Bearing Data

Required matrices:

| Field | Unit | Size | Description |
|---|---:|---:|---|
| `K_root_Nm_rad` | N*m/rad | `3x3` | Root stiffness matrix |
| `C_root_Nms_rad` | N*m*s/rad | `3x3` | Root damping matrix |

Degree-of-freedom order required by the current code:

1. flap
2. lag
3. torsion

You must also provide:

- sign convention for each root rotation
- whether the matrix is given in blade-local or another reference frame
- test or source traceability

## 4. Airfoil Aerodynamic Data

Recommended minimum content:

| Field | Unit | Description |
|---|---:|---|
| `alpha_deg` | deg | Angle of attack grid |
| `Re` | - | Reynolds number grid |
| `Mach` | - | Mach number grid |
| `Cl` | - | Lift coefficient table |
| `Cd` | - | Drag coefficient table |
| `Cm` | - | Pitching moment coefficient table |

Optional but strongly recommended:

- dynamic stall parameters
- post-stall extension model
- compressibility correction guidance
- radial station to airfoil-family mapping

## 5. Operating Conditions

Minimum per case:

| Field | Unit | Description |
|---|---:|---|
| `case_name` | - | Case identifier |
| `regime` | - | `hover`, `low_speed_forward_flight`, `wing_borne_cruise`, or `transition` |
| `density_kg_m3` | kg/m^3 | Air density |
| `true_airspeed_mps` | m/s | Freestream speed |
| `sideslip_deg` | deg | Sideslip angle |
| `climb_rate_mps` | m/s | Climb rate |
| `rotor_tilt_deg` | deg | Fixed tilt angle for the case |
| `shaft_angle_deg` | deg | Shaft/body geometric angle if applicable |
| `angular_speed_rad_s` | rad/s | Rotor speed |

## 6. Control Inputs

Minimum fields:

| Field | Unit | Description |
|---|---:|---|
| `collective_deg` | deg | Collective pitch |
| `lateral_cyclic_deg` | deg | Lateral cyclic pitch |
| `longitudinal_cyclic_deg` | deg | Longitudinal cyclic pitch |
| `psi_reference_deg` | deg | Reference azimuth definition |
| `rotorDir` | - | `+1` if physical rotation follows `+psi`, `-1` otherwise |

Also required:

- confirmation that `theta(psi) = collective + longitudinal*cos(psi) + lateral*sin(psi)` is the intended control law
- confirmation that `psi = 0` corresponds to the reference blade at `+x_S`
- confirmation of the sign of `Fz_S` and that engineering thrust is `-Fz_S`
- definition of positive blade pitch/torsion

## 7. Validation Data

To move from framework-integration mode toward quantitative use, provide:

- measured or trusted-reference hub six-component loads
- `0P` to `6P` harmonic content for at least one hover case
- `0P` to `6P` harmonic content for at least one forward-flight case
- control settings used in the validation runs
- data source and reference frame definition
