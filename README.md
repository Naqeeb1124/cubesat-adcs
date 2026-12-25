# 1U CubeSat Attitude Determination and Control System

MATLAB and Simulink simulation, verification, and magnetic control analysis for a 1U CubeSat in 500 km low Earth orbit.

![1U CubeSat ADCS Simulation Still](media/cubesat_adcs_still.png)

![3D Simulation Highlights](media/cubesat_adcs_loop.gif)

- Full 1080p60 animation: [media/cubesat_adcs_animation_1080p60.mp4](media/cubesat_adcs_animation_1080p60.mp4)
- Offline and GitHub Pages interactive 3D viewer: [web/index.html](web/index.html)
- Technical report with step-by-step derivations: [docs/CubeSat_ADCS_Report.pdf](docs/CubeSat_ADCS_Report.pdf)

## What Was Fixed in Part 1

Auditing the original repository uncovered four concrete bugs:

1. **Fixed inertial magnetic field in detumbling:** `build_bdot_detumble.m` used a constant field `[2e-5; 0; 4e-5]` T over 1000 s. Magnetic torque is always perpendicular to `B`, so the component along `B` is conserved: angular rate dropped from `0.734847 rad/s` (`42.10 deg/s`) to `0.402492 rad/s` (`23.06 deg/s`) and stayed there permanently.
2. **Excessive B-cross gain (`k = 4e5`):** Even with a rotating tilted dipole field, `k = 4e5` kills the transverse spin immediately and locks the remaining spin onto `B`, stalling detumbling past 12 hours. Replacing the field with a rotating tilted dipole and setting the gain from Avanzini and Giulietti (2012) reduces 51.6 deg orbit detumbling to `49.3 min` (`< 1 deg/s`) and `0.1038 deg/s` at 90 min.
3. **Nadir constant steady error:** Damping the absolute body rate while tracking a frame rotating at `n = 1.1e-3 rad/s` left a steady offset of `2 asin(Kd n / Kp) = 2.0169 deg`. Damping the rate relative to the rotating target frame with gyroscopic feedforward lowers steady ideal error to `0.003188 deg` (`< 0.01 deg`).
4. **Inverted magnetic momentum-dumping sign:** The original `Mag_Control` block commanded `m = -K(H x B)`, whose cross product with `B` added energy to the wheels and fought orbital pitch momentum. Reversing the sign and dumping only excess reaction wheel momentum unloads wheel speed from `26.93` to `0.2530 rad/s`.

## Part 2: Realistic 1U CubeSat Model

`build_realistic_adcs.m` builds `models/CubeSat_ADCS_Realistic.slx` with seven subsystems (`Orbit_And_Environment`, `Spacecraft_Dynamics`, `Actuators`, `Sensors`, `Attitude_MEKF`, `Mode_Manager` in Stateflow, and `Controllers`) and an `InitFcn` callback so the model opens and runs directly in Simulink.

- **Orbit and environment:** 500 km LEO with J2 oblateness, embedded degree-13 IGRF-13 (epoch 2025.0, `0.0000 nT` max difference vs MATLAB `igrfmagm`), Sun ephemeris with cylindrical Earth eclipse, and gravity-gradient, residual-dipole, aerodynamic-drag, and solar-radiation-pressure torques.
- **Spacecraft:** Asymmetric 1U inertia matrix (`diag([2.1, 1.9, 2.4])e-3` with off-diagonal products).
- **Actuators:** ISISPACE iMTQ magnetorquers (`0.20 A m^2` limit, strict `0.2 s / 1.0 s` blanking so dipole is identically `0` on every magnetometer sample) and three CubeSpace CW0017 reaction wheels (`0.23 mN m`, `8000 RPM` rated, `10000 RPM` max, viscous and Coulomb friction).
- **Sensors and estimation:** PNI RM3100 magnetometer, Bosch BMI088 gyroscope, six NanoSSOC-A60 sun sensors with eclipse blackout, and a 6-state multiplicative extended Kalman filter (Markley, 2003).
- **Mode manager:** Stateflow chart switching across `Detumble`, `Nadir_Pointing`, and `Desaturation` with hysteresis and a `2.5 deg/s` slew-rate cap.

### Verification Gate Results (MATLAB R2024b)

| Gate | Measured Result | Status |
|---|---|---|
| 1A: Fixed-field reproduction | `0.402492` vs exact `0.402492 rad/s` | PASS |
| 1B: Tilted-dipole AG2012 detumble | `0.1038 deg/s` at 90 min, `t < 1 deg/s = 49.3 min` | PASS |
| 1C: Nadir relative-rate fix | Absolute `2.0169 deg`, fixed `0.003188 deg`, wheel `26.93 -> 0.2530 rad/s` | PASS |
| 1D: RWA momentum conservation | Relative drift `1.199e-11` | PASS |
| 2A: Part 2 ideal match to Part 1 | `0.1038` vs `0.1078 deg/s` (diff `0.0040 deg/s`) | PASS |
| 2B: Asymmetric torque-free conservation | KE drift `2.421e-11`, `|H_I|` drift `1.423e-09` | PASS |
| 2C: MEKF consistency and MTQ blanking | `100.0%` within `+/-3 sigma`, mean NEES `4.91`, `max |m| @ mag = 0.00` | PASS |
| 2D: Manual Simulink open and run | Runs after `clear adcs_*`, `max |m| @ mag = 0.00` | PASS |
| 2E: 200-run Monte Carlo (estimated attitude) | `0/200` failed, detumble med `55.4 min` (P95 `75.2 min`), est. nadir med `0.091 deg` (P95 `0.110 deg`), min wheel margin `90.5%` | PASS |

The estimated nadir error is the error the on-board filter sees. The true pointing error is larger because the filter has no Sun reference in eclipse: the per-run mean has a median of `0.60 deg`, a P95 of `1.25 deg` and a maximum of `2.08 deg` over the 200 runs. In the nominal run it averages `0.16 deg` in sunlight and `1.59 deg` in eclipse, with a peak of `7.5 deg`. The filter was overconfident (mean NEES above 30) in 3 of the 200 runs.

## Part 3: Magnetic Control Analysis

- **Sharp detumbling decay rate (`src/part3_question_a_orbits.m`):** For `x' = -kappa (I - b b^T) x` with `|b'| <= W`, the exact supremum decay rate over all 3D unit-sphere curves is `(2/3) kappa` for `0 < kappa < 2W` (attained by small circles up to `sqrt(27/8) W` and by 90-deg-corner great-circle polygons up to `2W`) and `kappa/2 - sqrt(kappa^2/4 - W^2)` for `kappa >= 2W` (proved via a quadratic cone barrier), with a discontinuous drop of `W/3` at `kappa = 2W` and sharp constant `C* = 4/3`. Pulsed ON/OFF gain breaks `O(1/kappa)` freezing with logarithmic growth in `kappa_max / W`.
  The full proofs are in a manuscript in preparation and have not been peer reviewed.
- **200-run 5-law detumbling benchmark (`src/part3_detumble_benchmark.m`):** On 200 identical randomized realistic 1U cases, the zero-ephemeris Question A spectral momentum-scaled law achieves `45.03 min` median detumbling (vs `58.23 min` for Avanzini-Giulietti 2012, `-22.7%`, and `43.64 min` for Willis et al. 2024 at half the mean magnetic energy: `5.94` vs `12.06 A^2 m^4 s`). The projection law of Invernizzi and Lovera (2020) is the fastest of the five at `37.76 min`, with `6.33 A^2 m^4 s`. CasADi/IPOPT bang-bang minimum-time bounds are `6.14` to `15.84 min`.
- **Magnetic-only nadir pointing (`src/part3_magnetic_only_pointing.m`):** This is an ideal case with perfect attitude knowledge, a field that repeats every orbit, and no drag, solar-pressure or residual-dipole torques. Under full reaction-wheel failure on a 500 km 70 deg IGRF-13 orbit, DPRE periodic LQR converges in 5 sweeps (rel diff `2.75e-14`) with all six Floquet multipliers strictly inside the unit circle (`max |mu| = 0.01788 < 1`). On a 5-orbit nonlinear quaternion test from `55.0 deg`, PLQR and CasADi/qpOASES MPC both converge to `< 0.0001 deg`, with MPC reducing magnetic control energy by `32.4%` (`5.152` vs `7.624 A^2 m^4 s`).

## Reproducing Everything

Requirements: MATLAB R2024b (Simulink, Stateflow, Aerospace Toolbox, Control System Toolbox, Optimization Toolbox, Parallel Computing Toolbox) and CasADi 3.8.2 with IPOPT/qpOASES.

From the repository root in MATLAB:

```matlab
reproduce_all
```

To run only the automated verification gate suite on saved results:

```matlab
addpath('tests');
run_all_gates(false)
```

To inspect the interactive 3D animation offline, open `web/index.html` in any modern browser.

## Repository Structure

- `build_bdot_detumble.m`, `build_adcs_nadir.m`, `build_rwa_pointing.m`, `build_realistic_adcs.m`: Simulink model builders
- `models/`: Generated `.slx` Simulink models
- `src/`: Physics, IGRF-13, disturbances, MEKF, Part 1/2/3 verification, figure generation, and animation data export
- `tests/run_all_gates.m`: Automated pass/fail gate suite
- `reproduce_all.m`: Master script rebuilding all models, running all cases, and regenerating all figures
- `docs/CubeSat_ADCS_Report.pdf` and `docs/figures/`: Full technical report and vector/PNG figures
- `media/`: Rendered 1080p60 animation, README loop, hero still, and Earth textures
- `web/`: Offline and GitHub Pages Three.js interactive 3D viewer

## Credits

Earth imagery: NASA Blue Marble and Black Marble, and [Solar System Scope](https://www.solarsystemscope.com/textures/) textures ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), used in the animation and the still image with lighting and color changes. The browser viewer uses [Three.js](https://threejs.org/) (MIT).
