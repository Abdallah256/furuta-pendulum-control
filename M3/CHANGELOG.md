# Change log – Furuta pendulum

Dated history of the MATLAB/Simulink work. Older versions are kept as separate folders (`V1`, `V1.5`, `V2`) next to `V3`.

## 2026-12-04 – V3, update 1: cascade PID, recording, sim vs experiment
- PID gets an outer arm loop (θ1_ref = Ka·θ0 + Kb·θ0'), all 5 poles placed (−10 ± 10j, −271, −2.5 ± 2.5j): Kp 3.79, Ki 35.5, Kd 0.101, Ka −0.069, Kb −0.027. Now passes R5 (arm 16°, back to 0.6°), PM 52°, 36/36 plants; in M3 it balances and recovers from the push (13.5° peak) instead of drifting into SAFE.
- `M3_hybrid.m`: soft-limit test with a 60° limit (SAFE at 0.5 s), since no controller hits 180° any more.
- Dashboard RECORD button → `recordings/*.mat`; new `compare_sim_exp.m` (overlay, section 4.7 metrics for both, repeatability). Tested on simulated recordings only.

## 2026-12-04 – V3: Milestone 3 and the 130 rpm motor
- Motor is the GA25-370 **130 rpm** version: constants scaled from the 250 rpm datasheet (gear ×250/130), b_m = 0.114 N·m·s/rad. M2 gains recomputed (PID Kp 2.155 Ki 32.2 Kd 0.0075; PP and LQR in README).
- Torque limit now acts on the torque the arm feels, τ_cmd − b_m·θ0' (new *Torque limit* subsystem in `Furuta_ClosedLoop.slx` and the controller library). With the old clip on τ_cmd the stronger braking made every controller saturate and drop the pendulum.
- New `Furuta_Controller_Lib.slx`: one controller block (state estimate from encoder angles, **Stateflow supervisor** IDLE / RUN{SWING_UP{KICK, PUMP}, BALANCE} / SAFE, M2 balance controllers, torque limit), 2 ms sample time, used by the simulation and the ESP32 model.
- New `Furuta_M3_Sim.slx` (encoders with whole counts, push input), `M3_hybrid.m` (swing-up, push, e-stop tests; `figures/M3_*`), `furuta_dashboard.m` (live θ1, θ0, u, hybrid state + 3D CAD twin; simulation or ESP32 serial).
- Swing-up retuned for the 130 rpm motor: E_ref = 0.1·m1·g·l1, pump limit 0.03 N·m, arm centring kp0 = 0.03, kd = 0.03. Caught at 2.2 s, arm within 95°.
- New `Furuta_M3_HIL.slx` for the ESP32 + L298N (Simulink Support Package for Arduino, ESP32 core): own interrupt-based quadrature decoder, PWM/direction to the L298N, e-stop pin, serial link to the dashboard. Compiles; **not yet run on the rig**.
- `Furuta_SwingUp.slx` and `swingup_controller.m` removed (replaced by the Stateflow supervisor; still in V2).

## 2026-11-20 – V2, update 3: model comments and this log
- Every Simulink model and subsystem now has comment notes (light-blue boxes) that say what each part does: title and workspace variables, controllers, actuator, plant, data logging, and the equations inside the PID and motor subsystems. They are created by `tools/make_models.m`, so a rebuild keeps them.
- Added this `CHANGELOG.md`.

## 2026-11-20 – V2, update 2: GA25-370 motor model and the 3D demo
- The DC motor from the GA25-370 datasheet (12 V, 250 rpm) is now in Milestone 2 and the swing-up: driver V = (R/Kt)·τ_cmd (±12 V), motor τ = τ_cmd − b_m·θ0′ with b_m = Kt·Ke/R = 0.031 N·m·s/rad. Milestone 1 still validates the mechanics alone (ideal torque).
- `linear_model(p, eq, true)` adds the motor; all three controllers are designed on it and keep the motor's own pole at −73.5:
  - PID: poles −10 ± 10j, −73.5 → Kp = 0.676, Ki = 8.72, Kd = 0.0076.
  - Pole placement: poles −5 ± 5j, −15, −73.5 → K = [−0.198 −0.087 −0.989 −0.086].
  - LQR (same Bryson weights): K = [−0.764 −0.242 −3.015 −0.263].
- Phase margins 51° / 59° / 99°; all three controllers stable for all 36 perturbed plants.
- `Furuta_ClosedLoop.slx`: `ctrl` = 1 PID, 2 pole placement, 3 LQR; new *DC motor GA25-370* subsystem; motor voltage logged as `out.V`.
- Swing-up cancels the back-EMF while pumping (+b_m·θ0′); upright after 1.8 s.
- New `demo_balance.m`: one section per controller, 3D view (Multibody Explorer) in real time, released 20° from upright, 10 s per run. All three catch the rod up to 25°.
- `M2_control.m` always simulates 3 s from 10° for its tables.

## 2026-11-20 – V2, update 1: checked against the project description
- Added what Phases 1–2 ask for: eigenvalues of the hanging equilibrium, control requirements (`c.req`), gain/phase/delay margins, a tap (disturbance) test, all section 4.7 metrics, a requirements check and a 36-plant robustness check.
- LQR got a pendulum-speed weight (200°/s), which makes it robust to a 20 % longer pendulum.
- Motor/gearbox constants and friction documented in `params.m`; aluminium pendulum rod and metal shaft coupling confirmed.
- References section added to `EXPLANATION`; clean `Submission_M1_M2` folder and zip created.

## 2026-11-17 – V2: plant from our CAD
- Plant parameters taken from the team's SolidWorks export (`body.urdf`), corrected into `cad/furuta.urdf` (joints, tree, pivot location, materials: PLA arm, aluminium rod).
- Simscape plant built from the CAD meshes, inertias and joint frames; Milestone 1 validation against our Lagrange equations (0.14°, 8e-6 rad with an ideal rod).
- Swing-up demo (`swingup_controller.m`, `Furuta_SwingUp.slx`).
- `EXPLANATION`, `PRESENTATION_GUIDE` and `HOW_TO_BUILD_M1_M2` written.

## 2026-11-17 – V1.5: simplified version
- Same theory as V1 in a few short files, so it can be explained in the presentation. PID on θ1 only. Placeholder parameters.

## 2026-11-16 – V1: first full version
- Lagrange model, TA state-space model, Simscape model, cascade PID with anti-windup, pole placement, LQR and robustness sweeps (14 files). Placeholder parameters.
