# CubeSat ADCS

Attitude determination and control simulation for a 1U CubeSat in MATLAB/Simulink: B-dot detumbling with magnetorquers, quaternion PD pointing with reaction wheels, and nadir tracking with magnetic wheel desaturation.

The Simulink models are not drawn by hand. Each one is generated from a MATLAB script through the Simulink API (`new_system`, `add_block`, `add_line`), so a model can be rebuilt from scratch with different parameters by rerunning its script.

Report with the derivations and the debugging history: [`docs/CubeSat_ADCS_Report.pdf`](docs/CubeSat_ADCS_Report.pdf).

## Models

| Script | Generates | What it simulates |
|---|---|---|
| `build_bdot_detumble.m` | `CubeSat_ACS_Final_Verified` | Detumbling from a high initial tumble (0.5, -0.5, 0.2 rad/s) with a B-dot law on the magnetorquers |
| `build_rwa_pointing.m` | `CubeSat_RWA_Simple` | Three reaction wheels with a quaternion PD law and torque saturation |
| `build_adcs_nadir.m` | `CubeSat_ADCS_Nadir` | Nadir pointing: the target quaternion pitches at orbital rate, wheels track it, magnetorquers unload the wheels |
| `build_and_animate.m` | `CubeSat_Master_Build` | Wheels and magnetorquers together, followed by a 3D animation of the attitude history |

Pre-built copies of the four models are in `models/`.

## Method

- **Kinematics and dynamics.** Scalar-first quaternion kinematics, `q_dot = 0.5 * Xi(q) * w`, and Euler's equations with the wheel momentum included. Fixed-step RK4 (`ode4`).
- **Detumbling.** The magnetometer derivative is approximated from the body rate, `B_dot ≈ -w × B`, so the dipole command `m = -k (B × w)` needs only a magnetometer and a gyroscope. Torque is `m × B`.
- **Pointing.** PD on the vector part of the error quaternion and on the body rate, with each wheel torque saturated.
- **Desaturation.** A magnetic dipole proportional to the cross product of the total angular momentum (body plus wheels) and the field, limited to the magnetorquer capacity.
- **Environment.** The magnetic field is a simple rotating vector of fixed magnitude, parameterised by the orbital rate. It is not IGRF.

Parameters of the nadir-pointing model:

| Quantity | Value |
|---|---|
| Body inertia | diag(0.002, 0.002, 0.002) kg·m² |
| Wheel inertia | 1e-5 kg·m² per axis |
| Field magnitude | 40 µT |
| Orbital rate | 1.1e-3 rad/s |
| PD gains | Kp = 5e-4, Kd = 8e-3 |
| Wheel torque limit | 1e-3 N·m |
| Magnetorquer limit | 0.2 A·m² |
| Sample time | 0.1 s |

## Results

The report finds detumbling complete within roughly 90 minutes of simulated time, and stable tracking from the nadir controller. It also covers two problems found on the way:

- The first generated model would not compile because Simulink could not infer signal dimensions inside the MATLAB Function blocks. The fix was to set the port sizes explicitly from the build script.
- The first B-dot gain (1e-4) gave a time constant of about 300 years. A back-of-envelope check against the inertia and field strength showed the gain was the problem; it was raised to 4e5, with the dipole clamped at 0.2 A·m² and the quaternion renormalised in the integrator loop.

## Running it

Requires MATLAB with Simulink (developed on R2024b).

```matlab
build_adcs_nadir      % builds the model, runs it, leaves the logs in the workspace
visualize_cubesat     % 3D animation from the logged quaternion (Q_Log)
```

Each build script clears the workspace, writes its parameters to the base workspace, creates the model, and runs it.

## Limitations

- Ideal sensors: no noise, bias or estimator. The controller reads the true state.
- Simplified magnetic field and no disturbance torques (gravity gradient, drag, solar pressure, residual dipole).
- Identical inertia on all three axes.

## Roadmap

- [ ] IGRF magnetic field along a propagated orbit
- [ ] Magnetometer, gyroscope and sun-sensor models with noise and bias
- [ ] Attitude estimation (multiplicative extended Kalman filter) in the loop
- [ ] Gravity-gradient, aerodynamic and residual-dipole torques
- [ ] Realistic inertia tensor and wheel limits; a 3U configuration
- [ ] Monte Carlo over initial tumble rates and parameter errors

## Context

Individual project, Aerospace Engineering, Zewail City of Science and Technology (February 2026). More of my work: [portfolio](https://naqeeb1124.github.io/abdelrahman-portfolio/).
