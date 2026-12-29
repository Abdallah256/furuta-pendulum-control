# Modern Control Project: Furuta pendulum (ASU MCT414)

Rotary inverted (Furuta) pendulum: model, controllers, and real-rig hardware-in-the-loop.
State x = [θ0, θ0', θ1, θ1'] (arm angle, arm rate, pendulum angle, pendulum rate), θ1 = 0 upright, input τ (motor torque).

**Main report:** [M3/REPORT.pdf](M3/REPORT.pdf) (Team 7, final submission).

| Folder | Milestone | Start with |
|---|---|---|
| [M1](M1) | Modelling: nonlinear equations, linearisation, open-loop Simulink/Simscape model | `M1_model.m` |
| [M2](M2) | Control: PID, pole placement and LQR balance controllers, requirements and robustness checks | `M2_control.m` |
| [M3](M3) | Hybrid control (Stateflow swing-up + balance), ESP32 HIL firmware, dashboard, rig recordings | `README.md` in M3 |

All three folders hold the latest code (V5.5): GA25-370 250 rpm motor (34:1), model scaled from the measured 130 rpm motor, τmax = 1.04 N·m.
The commit history goes V1 → V1.5 → V2 → V3 → V4 → V5 → V5.5; each commit message says what changed and why.

Needs MATLAB with Simulink, Simscape Multibody, Control System Toolbox and Stateflow (M3: Simulink Coder + ESP32 support package for the firmware).
Open MATLAB in one folder (M1, M2 or M3) and run its start script; each folder is self-contained.
