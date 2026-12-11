# GNC portfolio: models, simulations and evaluation code
[![tests](https://github.com/MarioJCervantes/gnc-portfolio/actions/workflows/tests.yml/badge.svg)](https://github.com/MarioJCervantes/gnc-portfolio/actions/workflows/tests.yml)

Code behind the test reports on my portfolio site. Every number and figure in the reports can
be regenerated from this repository, in MATLAB (or GNU Octave) and C++17.

**Mario J. Cervantes**, guidance, navigation and control engineer.

## What is here

| Report | Topic | MATLAB / Octave | C++ |
|---|---|---|---|
| TR-01 | UWB navigation without GPS: ranging, multilateration, dilution of precision, UWB frame to GPS format, WGS-84 error check (eqs. 1.1–1.8) | `tr01_uwb/` Figs. 1.2, 1.2b, 1.3 | `geodesy.hpp`, `uwb.hpp`, apps `uwb_to_gps`, `dop_map` |
| TR-01B | Normal and lateral angles to a fuselage from a 4 × 4 range grid (eqs. 1.9–1.13) | `fig1_4b_angle_estimator.m` | `fuselage_angle.hpp`, app `fuselage_angle_mc` |
| TR-02 | Tilted-motor hexarotor: Newton–Euler model, allocation, adaptive sliding mode control (eqs. 1–36) | `tr02_hexarotor/` Figs. 2.5–2.8 | allocation check in `tests/` |
| TR-03 | Scoring LiDAR–inertial odometry against Vicon: time alignment, Umeyama alignment, ATE, RPE, attitude error (eqs. 3.1–3.6) | `score_flight.m` | `trajectory_eval.hpp`, app `eval_trajectory` |
| TR-04 | Shared swarm frame from RTK GNSS (eqs. 4.1–4.2) | | `swarm_frame.hpp` |
| TR-05 | Fossen 6-DOF underwater vehicle model with adaptive sliding mode control (eqs. 5.1–5.9) | `tr05_uuv/` | |

## Run it

**MATLAB (R2019b or newer) or GNU Octave 8:**

```matlab
cd matlab
run_all          % runs every script, prints the checks, writes PNGs to matlab/figures
```

**C++ (CMake 3.16+, a C++17 compiler, Eigen 3.3+):**

```bash
cd cpp
cmake -S . -B build && cmake --build build
./build/test_gnc            # 21 checks against the numbers published in the reports
./build/uwb_to_gps          # TR-01 worked example and conversion error
./build/dop_map             # HDOP/VDOP over the anchor layout, writes dop_map.csv
./build/fuselage_angle_mc   # Monte Carlo of the angle estimator
./build/make_synthetic_flight && ./build/eval_trajectory synthetic_estimate.csv synthetic_vicon.csv
```

`geodesy.hpp` and `fuselage_angle.hpp` use only `<cmath>`, so they also compile for a microcontroller
such as the Teensy 4.x.

### Scoring a real flight

Export the onboard estimate and the Vicon rigid body as CSV with the header
`t,x,y,z,qw,qx,qy,qz` (seconds, metres, unit quaternion body to world), then:

```bash
./build/eval_trajectory lio_estimate.csv vicon.csv 1.0
```

or, in MATLAB, `S = score_flight(readmatrix('lio_estimate.csv'), readmatrix('vicon.csv'))`.

## Expected output (checked)

| Quantity | Value |
|---|---|
| UWB fix (6, 3, −2) m in GPS format | 45.28732418°, 5.93212566°, 231 m |
| One degree at φ₀ = 45.287° | 111 319.5 m latitude, 78 319.1 m longitude |
| WGS-84 radii at φ₀ | M = 6 367 703 m, N = 6 388 946 m |
| Spherical-conversion error | 2.1 cm at 12 m, 8.7 cm at 50 m, 17.3 cm at 100 m |
| HDOP / VDOP inside the footprint at 2 m | 0.87–1.33 (median 0.94) / 0.64–1.46 |
| Angle estimator, 1σ at 0° tilt (assumed sensor) | 1.2° one row, 0.6° four-row average |
| Hexarotor allocation matrix | rank 6, condition number 6.1; hover at 279 rad/s on all rotors |
| Hexarotor ASMC, disturbance at t = 25 s | F = (−3.2, 2.9, 21.0) N, attitude held at 0° |

## Notes on honesty and sources

- **Reference implementations.** This code was written for the portfolio to reproduce the equations of the reports. It is not the original flight firmware. The original DX1 Teensy firmware is in [dx1-uwb-indoor-navigation](https://github.com/AirDX/dx1-uwb-indoor-navigation-FRA), the Simulink models and Navio2 ROS stack of the tilted-motor hexarotor are in [tilted-hexarotor-simscape](https://github.com/MarioJCervantes/tilted-hexarotor-simscape), and the ROS inspection stack is in [airdx-autonomous-inspection](https://github.com/AirDX/airdx-autonomous-inspection).
- **TR-02** reproduces the simulation of J. M. Arizaga, H. Castañeda and P. Castillo, "Adaptive
  Control for a Tilted-Motors Hexacopter UAS Flying on a Perturbed Environment," ICUAS 2019,
  pp. 171–177, with the parameters of that paper. Entry (2,3) of the allocation matrix is −11.63 × 10⁻⁶:
  with +11.63 the lateral forces of the six motors do not cancel, and hover would need only two rotors.
  The controller code also states the sign convention that makes the closed loop σ̇ = u_aux − Δ stable.
- **TR-01B** uses assumed sensor values (45° field of view, 1 m range, 1 cm noise), not flight data.
- **TR-03** ships with a synthetic test flight whose answer is known (0.120 s clock offset, known
  frame transform and drift), so the scoring can be checked. It is not a flight result.
- **TR-05** uses illustrative hydrodynamic coefficients of a plausible size; they were not identified
  for the VantTec vehicle. The controller there knows the exact model, so the result is a best case.

## Layout

```
matlab/   common/  tr01_uwb/  tr02_hexarotor/  tr03_dx1mini/  tr05_uuv/  run_all.m
cpp/      include/gnc/  apps/  tests/  CMakeLists.txt
latex/    technical_appendix.tex  (the Technical Appendix PDF)
```

MIT License.
