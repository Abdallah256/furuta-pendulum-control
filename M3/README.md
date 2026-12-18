# Furuta pendulum – Milestones 1, 2 and 3 (V5.5, 250 rpm motor)

Rotary inverted pendulum (Furuta), modelled from our own CAD, controlled by three controllers
(cascade PID, pole placement, LQR), swung up and balanced by a Stateflow supervisor, and run
on the real rig with the same controller block on an ESP32 (hardware in the loop).

All numbers below are from this folder: re-running the scripts gives them again.
The day-by-day history of the tuning and the rig runs is in `CHANGELOG.md`; the wiring is in `WIRING.md`.

**Milestone 3 report:** `REPORT.pdf` (source `REPORT.md`; rebuild the PDF with `tools/md2html.mjs`, which needs the npm packages katex and markdown-it, then print the HTML).

## How to run

Open MATLAB **in this folder** (R2025a or newer, with Simulink, Simscape Multibody, Stateflow,
Control System Toolbox, Optimization Toolbox). Then run, one section at a time (Ctrl+Enter):

| Run | What it does | Time |
|---|---|---|
| `M1_model.m` | Milestone 1: CAD Simscape model vs our nonlinear equations, linear model | ~15 s |
| `M2_control.m` | Milestone 2: designs the three controllers, checks the requirements, margins and robustness | ~25 s |
| `M3_hybrid.m` | Milestone 3 in simulation: swing-up, catch, balance, push, e-stop, soft limit | ~25 s |
| `furuta_dashboard` (or double-click `open_dashboard.bat`) | dashboard + 3D digital twin; Source = Simulation, or ESP32 on the rig | live |

Every model loads its variables itself (`setup_workspace.m` runs on model open).
Figures and tables are written to `figures/`.

## The rig

| Part | What we used |
|---|---|
| Arm | printed encoder holder on the motor shaft (brass coupler) |
| Pendulum | 5 mm steel Allen key (118 × 33 mm legs) in a blue aluminium coupler on the encoder shaft |
| Motor | GA25-370, 12 V, **250 rpm** (34:1), with its own encoder (arm angle, 1496 counts/rev). Until 2026-12-18 the 130 rpm version |
| Pendulum encoder | 600 ppr optical, ×4 = 2400 counts/rev |
| Driver / controller | L298N, ESP32-WROOM, 500 Hz (2 ms) |
| E-stop | hardware: cuts the 12 V. The ESP32 pin D13 (wired to GND) tells the supervisor |

**Model parameters** (TA notation, `params.m`). Masses weighed, everything else from the CAD (`cad/furuta.urdf`):

| m1 | l1 | L0 | J1 | J0 |
|---|---|---|---|---|
| 33.0 g | 32.0 mm | 59.7 mm | 4.43e-5 kg·m² | 2.2e-5 kg·m² |

- The Allen key is bent: its short leg lies along the pivot axis. This adds a product of inertia, so the model uses h = m1·L0·l1 + Iyz and I0 = J0 + Jm + m1·L0² + Iyy. For a thin rod these extra terms are 0 and the equations are the TA ones.

**Motor** (`params.m`, section 3). Measured on the rig on the 130 rpm motor (`motor_id_fit.m` with `tools/motor_id/motor_id.ino`) and scaled to the 250 rpm motor by the gear ratio (Ke, Kt × 0.52; Jm × 0.52²). `p.motor.rpm = 250` (or 130) selects the motor:

| Motor | R | Ke = Kt | b_m = Kt·Ke/R | Jm (rotor, at the output shaft) | stall torque | torque limit used |
|---|---|---|---|---|---|---|
| **250 rpm (used)** | 6.6 Ω | 0.723 V·s/rad | 0.079 N·m·s/rad | 6.8e-3 kg·m² | 1.31 N·m | **1.04 N·m** |
| 130 rpm (until 2026-12-18) | 6.6 Ω | 1.39 V·s/rad | 0.29 N·m·s/rad | 2.5e-2 kg·m² | ~2.5 N·m | 2.0 N·m |

- The rotor, seen through the gearbox, dominates the arm inertia (I0 = 0.0069 kg·m² with the 250 rpm motor, 0.025 with the 130 rpm one; the printed arm and encoder alone are ~1.5e-4). Jm was fitted on a rig swing-up of the 130 rpm motor (least squares, θ0'' ≈ 39·u − 9·θ0').
- The 130 rpm motor's gearbox had play that the arm encoder (on the motor shaft, before the gearbox) cannot see; every controller shook. That is why it was replaced.
- Pendulum bearing friction, measured from a free swing: about 2.5e-4 N·m (Coulomb); as viscous friction b1 = 7.3e-5 N·m·s/rad.
- Top arm speed at 12 V is about 16.6 rad/s (250 rpm motor; ~8 rad/s with the 130 rpm one). Motor + L298N start voltage, measured with `tools/rig_test`: 3.6 V (+) / 1.7 V (−).

## Milestone 1 – model (`M1_model.m`)

- **Simscape (CAD bodies) vs our nonlinear equations:** max difference 8.2e-6 rad (free swing from hanging) and 1.1e-5 rad (fall from near upright).
- **Linear model at upright** (state x = [θ0, θ0', θ1, θ1'], input torque τ): open-loop poles 0, 0, **+11.1**, −12.0 rad/s. One unstable pole: the pendulum falls with a time constant of 90 ms.
- Controllable and observable (rank 4).

## Milestone 2 – controllers (`M2_control.m`, `controllers.m`)

With the motor's back-EMF in the model, the upright poles are 0, −12.7, −10.9, **+11.1**.
The −12.7 pole is the arm speed braked by the motor; all designs leave it where it is.

**Requirements** (released 10° from upright): R1 settling < 1.3 s, R2 damping ≥ 0.7, R3 phase margin ≥ 45°, R4 |τ| ≤ τmax = 1.04 N·m (brief saturation allowed), R5 arm within ±35° and back to 0.

| Controller | Design | Gains |
|---|---|---|
| Cascade PID | PID on θ1 + outer arm loop θ1_ref = Ka·θ0 + Kb·θ0'. Poles −10 ± 10j, −12.7 (pendulum), −2.5 ± 2.5j (arm) | Kp = 6.34, Ki = 32.8, Kd = 0.302, Ka = −0.050, Kb = −0.020 |
| Pole placement | τ = −K·x, poles −5 ± 5j, −15, −12.7 | K = [−0.492 −0.253 −5.20 −0.432] |
| LQR | Bryson: arm 40°, pendulum 10°, pendulum speed 100 °/s, then R × 8 (R = 8/τmax² = 7.40) | K = [−0.527 −0.313 −7.12 −0.604] |

| Released 10° from upright | Settling | Overshoot | Max arm | Phase margin | Stable plants (of 36) | All of R1–R5 |
|---|---|---|---|---|---|---|
| Cascade PID | 0.96 s | 72 % | 26.5° | 52° | 36 | yes |
| Pole placement | 0.96 s | 58 % | 28.9° | 58° | 36 | yes |
| LQR | 1.14 s | 43 % | 27.5° | 76° | 36 | yes |

- Robustness: the 36 plants are Jm ×0.4…1.3 and m1, l1 ±20 %.
- The 10° test saturates the torque briefly (1.04 N·m for ~0.1–0.2 % of the time), which R4 allows.
- Tables: `figures/M2_results.csv`, `figures/M2_results_disturbance.csv`; figures `figures/M2_*.png`.

## Milestone 3 – hybrid control, simulation and rig

### One controller block, in simulation and on the ESP32

`Furuta_Controller_Lib.slx` holds one library block, **Furuta controller**, used by both
`Furuta_M3_Sim.slx` (simulation) and `Furuta_M3_HIL.slx` (ESP32). It runs every 2 ms.

- **In:** the two encoder angles (θ1 = π hanging, so the rig must be switched on with the pendulum hanging still), start, e-stop, ctrl (1 PID, 2 PP, 3 LQR).
- **Speeds:** the difference of the encoder angle over one sample, low-pass filtered at 25 Hz.
- **Stateflow supervisor** (below), then the M2 controller picked by ctrl, then the torque limit.
- **To the motor** (ESP32): V = (R/Kt)·τ, a start voltage is added to beat the friction (3.3 V while the arm is still, 0.7 V once it moves), clipped to ±12 V → PWM on the L298N.

### Stateflow supervisor (`controllers.m`, section 5)

```
IDLE ──[start && ~estop]──► SWING_UP ── KICK (0.26 N·m, 0.2 s) ──► PUMP
                               ▲            │ [|θ1| < 20° && |θ1'| < 4 rad/s]
                               │            ▼
                               └─[|θ1| > 45°]── BALANCE
any state ──[estop || |θ0| > 180°]──► SAFE (motor off) ──[~estop && ~start]──► IDLE
```

| State | mode | Torque |
|---|---|---|
| IDLE | 0 | 0, waiting for START |
| SWING_UP / KICK | 1 | 0.26 N·m for 0.2 s: a pendulum hanging at rest has no swing to pump |
| SWING_UP / PUMP | 1 | energy pumping: E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1), τ = sat(kE·(E − E_ref)·θ1'·cos θ1 − kp0·θ0 − kd·θ0', ±0.41) + ½·b_m·θ0' |
| BALANCE | 2 | the M2 controller picked by ctrl |
| SAFE | 3 | 0, motor off, until the e-stop is released and STOP is pressed |

- 250 rpm motor: kE = 40, E_ref = 0.10·m1·g·l1, kp0 = 0.083, kd = 0.0083, pump limit ±0.41 N·m (130 rpm motor: kE 30, E_ref 0.03·m1·g·l1, kp0 0.3, kd 0.03, ±1.5 N·m, kick 0.5 N·m). The arm gains scale with I0; the kick keeps the old kick *voltage*, because the motor's start voltage does not scale with the gear ratio.
- The catch only accepts a slow pendulum (|θ1'| < 4 rad/s): faster than that, the arm hits the motor's top speed while catching and loses it.
- Only half the back-EMF is cancelled while swinging: full cancelling made the arm run away on the rig.

### Simulation (`M3_hybrid.m`)

`Furuta_M3_Sim.slx` = the controller block + encoders (whole counts) + the ESP32's motor chain (start voltages, friction voltage, measured back-EMF braking 0.65·Ke) + the CAD Simscape plant with Coulomb bearing friction. With these it matches the rig: catch at 1.75 s in simulation vs 1.2–2.0 s on the rig (`tools/report_sim_vs_rig.m`, `figures/report_sim_vs_rig.png`).

Test: start hanging at rest, push on the pendulum at 8 s (0.005 N·m for 50 ms = 3.2 rad/s kick).

| ctrl | Caught at | Max arm while swinging | Push: peak θ1 | Recovered (±2°) | Balancing at end |
|---|---|---|---|---|---|
| Cascade PID | 1.75 s | 88° | 9.0° | 3.6 s | yes |
| Pole placement | 1.75 s | 90° | 9.4° | > 4 s (slow 2–3° sway) | yes |
| LQR | 1.75 s | 92° | 8.2° | 0.8 s | yes |

- Largest 50 ms push survived: PID and LQR 0.010 N·m, PP 0.008 N·m (130 rpm motor: 0.0065–0.0075).

- **E-stop** while balancing → SAFE at once, τ = 0 (`figures/M3_estop.png`).
- **Soft limit**, tested with the limit set to 30°: SAFE at 0.21 s, motor off.
- Figures: `figures/M3_swingup_push.png`, `figures/M3_estop.png`; table `figures/M3_results.csv`.

### On the rig (ESP32, 250 rpm motor, 2026-12-18)

Swing-up from hanging at rest, balance until STOP, a few hand taps. Balance numbers from 1 s after the catch, before any tap:

| Controller (recording) | Caught at | Balanced | θ1 rms / max | Arm range | u rms | At torque limit |
|---|---|---|---|---|---|---|
| Cascade PID (`ESP32_ctrl1_20261218_144150`) | 1.21 s | 13 s, then the motor fault below | 1.08° / 3.8° | −16…+28° | 0.16 N·m | 0 % |
| Pole placement (`ESP32_ctrl2_20261218_144435`) | 2.01 s | 31 s, until STOP | **0.85° / 4.2°** | −22…+43° | 0.23 N·m | 0.1 % |
| LQR (`ESP32_ctrl3_20261218_144902`) | 1.60 s | 34 s, until STOP | 2.29° / 11.1° | −36…+63° | 0.72 N·m | 5.9 % |

- A 24° hand tap on the PID matched a simulated 0.010 N·m push (23°) in size and shape (`figures/report_push_pid.png`).
- The LQR chatters most (largest θ1' gain); PID and PP are calm.
- **Known fault:** in 4 of the 10 runs the arm did not move for a while although up to 12 V was commanded, always with the arm near home (θ0 −4…0°). Suspect a tight spot in the new gearbox or coupling, or a loose motor wire. Still being checked.

#### Earlier runs (130 rpm motor, 2026-12-07)

**Swing-up + balance**, 20 s runs from hanging at rest, stopped with STOP. Balance numbers from 1 s after the catch:

| Controller | Caught at | θ1 rms / max | Arm range | u rms / max | Figure |
|---|---|---|---|---|---|
| Cascade PID | 1.86 s | 2.9° / 7.5° | −14…+30° | 1.6 / 2.7 N·m | `figures/rig_balance_pid.png` |
| Pole placement | 1.32 s | 3.1° / 8.7° | −13…+45° | 1.5 / 3.0 N·m | `figures/rig_balance_pp.png` |
| LQR | 1.78 s | 4.0° / 12.5° | −26…+39° | 1.6 / 3.1 N·m | `figures/rig_balance_lqr.png` |

**Push tests**, 30 s, taps by hand on the pendulum tip (tap strength not controlled, one run per controller):

| Controller | First catch | Knocked over | Caught again | Balancing at end | Figure |
|---|---|---|---|---|---|
| Cascade PID | 1.88 s | once | after 1.9 s | yes | `figures/rig_push_pid.png` |
| Pole placement | 1.34 s | twice | after 0.4 s, then not: the arm passed 180° → SAFE | no (motor off, as designed) | `figures/rig_push_pp.png` |
| LQR | 2.30 s | once | after 0.5 s | yes | `figures/rig_push_lqr.png` |

- Taps that only leaned the pendulum were absorbed: up to ~19° (LQR) and ~17° (pole placement).
- Recordings: `recordings/rig_balance_*.mat`, `recordings/rig_push_*.mat` (columns θ0, θ1, u, mode, every 20 ms). Summary table `figures/rig_results.csv`.
- **Known weakness:** after a fall the swing-up starts from wherever the arm is. With the arm already far off centre, the arm centring kp0 is too weak and the arm can reach the 180° soft limit (the pole-placement failure above).

### Running it on the rig

1. Wire it as in `WIRING.md` (pins also in `params.m`, section 5). Motor supply OFF.
2. Open `Furuta_M3_HIL.slx` → Hardware tab → set the COM port → **Build, Deploy & Start**. Close its serial monitor afterwards.
3. With the **pendulum hanging still and the arm centred**, reset the ESP32 (the encoders count from there).
4. Run `furuta_dashboard`, Source = **ESP32**, same COM port. Turn the arm and pendulum by hand and check the twin follows.
5. Motor supply ON, e-stop in reach, pick the controller, press START.

The dashboard also has STOP, E-STOP, PUSH (simulation only) and RECORD (saves t, θ0, θ1, u, mode, ctrl to `recordings/`).
After an E-STOP: release it, press STOP, then START.

## Files

| File | What it is |
|---|---|
| `params.m` | CAD numbers, TA parameters, measured motor, friction, hardware (sample time, encoders, pins) |
| `controllers.m` | requirements (section 0), PID / pole placement / LQR (1–3), swing-up and supervisor settings (4–5) |
| `setup_workspace.m` | the variables every model needs (runs when a model opens) |
| `furuta_eom.m`, `linear_model.m` | nonlinear equations of motion; linearisation (upright / hanging, with or without the motor) |
| `M1_model.m`, `M2_control.m`, `M3_hybrid.m` | the three milestones |
| `demo_balance.m` | release the pendulum from a chosen angle and watch each controller catch it |
| `Furuta_OpenLoop.slx`, `Furuta_ClosedLoop.slx` | M1 open-loop and M2 closed-loop models (CAD Simscape plant) |
| `Furuta_Controller_Lib.slx` | the shared controller block (state estimate, Stateflow supervisor, controllers, torque limit) |
| `Furuta_M3_Sim.slx` | M3 simulation: controller + encoders + motor chain + CAD Simscape plant (+ push input) |
| `Furuta_M3_HIL.slx` | M3 on the ESP32: controller + encoders, L298N PWM/direction, e-stop pin, serial to the dashboard |
| `furuta_dashboard.m`, `open_dashboard.bat` | dashboard + 3D digital twin (simulation or ESP32) |
| `compare_sim_exp.m` | runs recorded with the dashboard's RECORD (`recordings/ESP32_*.mat`) vs the same test in simulation |
| `motor_id_fit.m`, `tools/motor_id/motor_id.ino` | motor identification on the rig (step tests) |
| `tools/rig_test/rig_test.ino` | Arduino sketch to check wiring, encoders and motor without Simulink |
| `tools/make_models.m` | rebuilds every Simulink model from code (`make_models('M3')`: only the M3 ones; then set the COM port again) |
| `tools/fix_urdf_v2.m` | turned the SolidWorks export into `cad/furuta.urdf` (needs the raw export, not included; the result is) |
| `cad/` | URDF, meshes and the URDF import model |
| `figures/`, `recordings/` | all result figures and tables; the rig recordings |
