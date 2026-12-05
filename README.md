# Fault-Tolerant Sliding Mode Control of a Quadrotor

MATLAB and Simulink code from my MS research in Mechanical Engineering at the University of New Hampshire (2017 to 2019). The work covers a nonlinear quadrotor model, a dual-loop controller (sliding mode control for attitude and altitude, PID for position), and an additive fault-tolerant control term that compensates for partial loss of rotor effectiveness.

The quadrotor was studied as an Earth-based test platform for spacecraft formation control, so the controller has to keep tracking a trajectory when an actuator degrades in flight.

![Nominal tracking: attitude, altitude and position against the desired response](results/nominal_system_response.png)

## What is in this repository

| Folder | Contents |
|---|---|
| `thesis_model/` | `QuadSimTrans.slx`, the full 6-DOF Simulink model with rotational and translational dynamics, the attitude and altitude sliding mode controllers, the outer position loop, a sliding mode state observer, and the fault detection and compensation blocks. `QuadrotorDynamics.m` sets the physical parameters and controller gains, runs the model, and produces the state, control input, flight path, and phase plane plots. |
| `dscc_2018/` | The earlier attitude and altitude model (`QuadFDI.slx`) and its driver script (`Quadrotor.m`) from the ASME DSCC 2018 paper, plus `plotter.m` and the saved simulation outputs (`*.mat`) that compare the SMC and SMC-PID responses. |
| `calibration/` | `LoadCellAeroConstant.m`, the load cell calibration and the fit that gives the rotor thrust constant from measured thrust against rotor speed. `powerfit.m` is the fit function MATLAB generated for that script. |
| `results/` | Plots exported from the thesis model simulations in 2018. |

## Approach

**Model.** Twelve states (roll, pitch, yaw, x, y, z and their rates). Rotor speeds map to the four control inputs through the thrust constant `Kf` and the moment constant `Km`. Mass, arm length and inertias are set at the top of each script. The `calibration/` script shows how a thrust constant was fitted from load cell measurements of a test motor.

**Nominal control.** The inner loop is a sliding mode controller on attitude and altitude. Each channel has a sliding surface `s = c*e + de/dt`, a reaching gain `k`, and a saturation function with a boundary layer in place of the sign function to reduce chattering. The outer loop is a PID position controller that sets the desired roll and pitch.

**Gain bounds.** Bounds on the SMC gains come from a Lyapunov stability analysis. The gains were then tuned inside those bounds with particle swarm optimization (see "Not included" below).

**Faults.** An actuator fault is modeled as a fractional loss of rotor speed on one or more motors (`F1` to `F4` in the scripts, 0 for a healthy rotor). The model includes a sliding mode state observer and a fault detection block, and the fault-tolerant controller adds a compensating term to the nominal control law.

## Results

Trajectory tracking on a helical flight path, nominal case:

![Flight path against the desired helix](results/nominal_flight_path.png)

Tracking error phase planes for the same run. The circle marks the initial error and the star the final error:

![Phase plane trajectories for each controlled state](results/nominal_phase_plane.png)

Response with a rotor fault introduced during the flight:

![System response with a rotor fault](results/fault_system_response.png)

## Running it

1. Open MATLAB with Simulink. The models were last saved in R2017b (`QuadSimTrans.slx`) and R2017a (`QuadFDI.slx`).
2. `cd thesis_model` and run `QuadrotorDynamics.m`. Set `F1` to `F4` near the top of the script to inject rotor faults.
3. For the DSCC 2018 comparison plots, `cd dscc_2018` and run `plotter.m`. It reads the saved `*.mat` outputs and does not need Simulink.
4. `calibration/LoadCellAeroConstant.m` needs the Curve Fitting Toolbox.

## Notes on the state of the code

- The files are the originals from 2017 and 2018. I have not edited them for publication, so they read like research code: parameters are set at the top of each script and there are commented-out experiments throughout.
- I have not re-run the models on a current MATLAB release.
- `dscc_2018/Quadrotor.m` has an unfinished observability stub (the two lines under `% Observability Analysis`). Comment those out before running it.

## Not included

- **PSO tuning scripts.** The particle swarm optimization code was joint work with a lab mate, John McCormack, who is a co-author on the DSCC paper. It is not mine alone to publish.
- **Flight controller firmware.** The on-board code was adapted from Tinnakon Kheowree's publicly posted Arduino Due quadrotor code and is not my original work.
- **Papers.** See the links below.

## Publications

- S. Khatiwada, "Control Strategy of Multirotor Platform under Nominal and Fault Conditions using a Dual-Loop Control Scheme used for Earth-Based Spacecraft Control Testing," MS thesis, University of New Hampshire, 2019. https://scholars.unh.edu/thesis/1276
- S. Khatiwada, J. McCormack, M.-W. Thein, "Particle Swarm Optimization Tuning of Fault Tolerant Sliding Mode Control for Quadrotor," ASME Dynamic Systems and Control Conference, 2018. https://findscholars.unh.edu/display/publication549177
- S. Khatiwada, A. Masters, A. Cantara, M. Goulet, M.-W. Thein, "Control of an Earth-Based Satellite Test Platform through Vision Based Position Measurement," AAS/AIAA Space Flight Mechanics Meeting, 2019. https://findscholars.unh.edu/display/publication549173

## About this repository

The code and plots are from 2017 and 2018. This README and the folder layout were put together in December 2026 with AI assistance.
