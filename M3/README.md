# Furuta pendulum – V3: Milestone 3 (Stateflow, dashboard + digital twin, ESP32 HIL)

V3 = V2 (CAD plant, Milestones 1 and 2) **+ Milestone 3**, with the real motor: **GA25-370, 12 V, 130 rpm**.
The M1/M2 theory, the CAD fixes and the presentation guides are in `V2` (`README.md`, `EXPLANATION`); this file covers what is new.

Open MATLAB in this folder and run, one section at a time (Ctrl+Enter):

| Run | What it shows |
|---|---|
| `M1_model.m` | Milestone 1 (unchanged; the motor is not in M1) |
| `M2_control.m` | Milestone 2 with the 130 rpm motor |
| `M3_hybrid.m` | Milestone 3 in simulation: swing-up, catch, balance, push, e-stop |
| `furuta_dashboard` | the dashboard + digital twin; **Source = Simulation** now, **ESP32** on the rig |

## What changed from V2

1. **Motor 130 rpm** (`params.m`, section 3). No datasheet for this version, so the 250 rpm datasheet is scaled: same motor, gear ratio ×250/130 (≈ 65). At the output shaft Kt = 1.04 N·m/A, Ke = 0.88 V·s/rad, R = 8 Ω, so the back-EMF braking is **b_m = 0.114 N·m·s/rad** (3.7× the 250 rpm one). Replace with datasheet values if you get them.
2. **Torque limit on what the arm feels.** The motor gives τ = τ_cmd − b_m·θ0'. With the stronger braking, a plain ±0.2 N·m clip on τ_cmd is used up by the braking and the pendulum falls even from 10°. So the limit now acts on τ_cmd − b_m·θ0' (subsystem *Torque limit*, same in M2 and M3).
3. `Furuta_SwingUp.slx` / `swingup_controller.m` are replaced by the Stateflow supervisor (they stay in V2).

## Milestone 2 with the 130 rpm motor

- Upright poles 0, −271, −10.8, +10.9; hanging 0, −271, −0.03 ± 10.8j. The −271 pole is the arm speed braked by the motor.
- **Cascade PID** (new in V3): the PID on θ1 gets an outer arm loop that leans the pendulum reference, θ1_ref = Ka·θ0 + Kb·θ0'; then e = θ1 − θ1_ref, τ = Kp·e + Ki·∫e + Kd·θ1'. All 5 closed-loop poles placed together: −10 ± 10j, −271 (pendulum loop, as before) and −2.5 ± 2.5j (arm). Kp = 3.79, Ki = 35.5, Kd = 0.101, Ka = −0.069, Kb = −0.027.
- PP K = [−0.731 −0.312 −3.31 −0.286]. LQR K = [−0.764 −0.383 −4.08 −0.365].
- Phase margins 52° / 59° / 73°; all three stable for all 36 perturbed plants.

| Released 10° from upright | Settling (s) | Overshoot | Max arm (°) | Final arm (°) | Peak τ (N·m) | Peak V |
|---|---|---|---|---|---|---|
| Cascade PID | 0.80 | 57 % | 16.1 | 0.6 | 0.2 | 5.0 |
| Pole placement | 0.80 | 41 % | 15.5 | 0.2 | 0.2 | 4.4 |
| LQR | 0.81 | 37 % | 15.0 | 0.2 | 0.2 | 4.9 |

All three controllers now pass all five requirements. (A PID on θ1 alone fails R5: it cannot see the arm, which drifts away. That was the V2 result; the outer arm loop fixes it.)

## Milestone 3

### One controller block, used in simulation and on the ESP32

`Furuta_Controller_Lib.slx` holds one library block, **Furuta controller**. `Furuta_M3_Sim.slx` and `Furuta_M3_HIL.slx` both use it, so the simulated and the real controller are the same blocks. It runs every **2 ms (500 Hz)**.

- **In:** the two encoder angles (θ1 = π hanging, the rig is switched on with the pendulum hanging), start, e-stop, ctrl (1 PID, 2 PP, 3 LQR).
- **State estimate:** encoders give angles only. The speeds are the difference of the angle over one sample, low-pass filtered at 25 Hz. θ1 is wrapped to [−π, π).
- **Supervisor (Stateflow)**, see below.
- **Balance controllers:** the M2 PID / PP / LQR, in an enabled subsystem that runs only in BALANCE (the PID integral restarts at every catch).
- **Torque limit** as above. **Out:** τ_cmd, mode, state estimate.

### Stateflow supervisor (hybrid states)

```
IDLE ──[start && ~estop]──► RUN ┌─ SWING_UP ┌ KICK ──after(0.1 s)──► PUMP ┐
  ▲  ◄──────[~start]──────────  │           └──────────────────────────────┘
  │                             │      │ [|θ1| < 20° && |θ1'| < 6 rad/s]   ▲ [|θ1| > 45°]
  │                             │      ▼                                   │
  │                             └─ BALANCE ────────────────────────────────┘
  │                               │ [estop || |θ0| > 180°]  (checked first)
  └──[~estop && ~start]── SAFE ◄──┘                         IDLE ──[estop]──► SAFE
```

| State | mode | Torque |
|---|---|---|
| IDLE | 0 | 0 (waiting for START) |
| SWING_UP / KICK | 1 | 0.015 N·m for 0.1 s: a hanging pendulum at rest has no swing to pump |
| SWING_UP / PUMP | 1 | **energy pumping, inside the state:** E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1); τ = sat(kE·(E − E_ref)·θ1'·cos θ1 − kp0·θ0 − kd·θ0', ±0.03) + b_m·θ0' |
| BALANCE | 2 | the M2 controller picked by ctrl; the arm is held where it caught, then brought back to 0 (time constant 2 s) |
| SAFE | 3 | 0, motor off, until e-stop is released and STOP is pressed |

- **Capture guard** on θ1 **and its rate**: |θ1| < 20° and |θ1'| < 6 rad/s (with E = 0 the pendulum passes 20° at about 3.8 rad/s).
- **Safety fallback**: e-stop, or the arm beyond ±180° (soft limit, the pendulum encoder cable rides on the arm) → SAFE. A pendulum that falls past 45° goes back to PUMP and tries again.
- Changes to the V2 swing-up, all tuned in simulation for the 130 rpm motor: pump to E_ref = 0.1·m1·g·l1 (slightly above upright, so the arm terms cannot stop it just short of the catch zone), pump limit 0.03 N·m, arm centring kp0 = 0.03 and damping kd = 0.03 (arm stays within 95°). Numbers: `controllers.m`, section 5.

### Results in simulation (`M3_hybrid.m`, `figures/M3_*`)

Starting hanging at rest, encoders with whole counts, 2 ms sampling, 130 rpm motor + CAD Simscape plant; push = 0.006 N·m for 50 ms on the pendulum at t = 8 s.

| ctrl | Caught at | Max arm while swinging | Push: peak θ1 | Recovered (±2°) | Peak V | End |
|---|---|---|---|---|---|---|
| Cascade PID | 2.17 s | 95° | 13.5° | 0.50 s | 6.8 | balancing |
| Pole placement | 2.17 s | 95° | 22.8° | 0.59 s | 10.6 | balancing |
| LQR | 2.17 s | 95° | 24.5° | 0.52 s | 11.0 | balancing |

- **E-stop** while balancing → SAFE at once, τ = 0 (`figures/M3_estop.png`).
- **Soft limit** tested with the limit set to 60° during swing-up (the arm reaches 95°): SAFE at 0.5 s, motor off.
- The speed estimate makes τ_cmd jitter by about 0.06 N·m RMS (≈ 0.5 V) while balancing. A lower filter cut-off reduces it but costs catch time, and at 15 Hz the push is no longer recovered. A Kalman observer would be the next step if the motor buzzes.

### Dashboard + digital twin (`furuta_dashboard.m`)

One window: the **3D twin** from our CAD meshes (same frames as the Simscape model, moved by the measured θ0 and θ1), live **θ1, θ0, u**, and the **active hybrid state** as a coloured lamp. Buttons START / STOP / E-STOP / PUSH / **RECORD**, and a controller menu. RECORD saves the run (t, θ0, θ1, u, mode, ctrl) to `recordings/<source>_ctrl<n>_<time>.mat`.

### Simulation vs experiment (`compare_sim_exp.m`)

For every recorded rig run (`recordings/ESP32_*.mat`) it simulates the same test in `Furuta_M3_Sim.slx` (same controller, START from hanging, push at the same time, sized to give the same peak θ1, because the push torque by hand is unknown), overlays the two (`figures/simexp_*.png`) and writes the section 4.7 metrics for both (`figures/sim_vs_exp.csv`: catch time, steady-state errors, push peak, peak time, overshoot, fall time, recovery, IAE/ISE/ITAE, peak/RMS u) plus mean ± std over repeated runs (`figures/repeatability.csv`).

Recording a run: pendulum hanging → RECORD → START → balance ~3 s → one push → ~3 s → RECORD again. At least twice per controller.

- **Simulation:** runs `Furuta_M3_Sim.slx` in real time and reads its *To dashboard* signal.
- **ESP32:** reads 18-byte packets from the board over USB (0xAA 0x55 + 4 singles: θ0, θ1, u, mode, every 20 ms) and sends 3-byte commands back (0xA5, start + 2·estop, ctrl).

### Hardware (ESP32 + L298N)

Pins, encoder resolutions and sign switches are in `params.m`, section 5 (defaults: arm encoder 32/33, pendulum encoder 25/26, ENA 27, IN1/IN2 18/19, e-stop 13). The e-stop button must **also cut the motor supply**; the pin only tells the supervisor.

`Furuta_M3_HIL.slx` (built by `make_models('M3')`, compiles for **ESP32-WROOM**) = the same controller block with real I/O:

- **Encoders:** our own x4 quadrature decoder: an External Interrupt (CHANGE) on each A/B pin reads both pins and adds ±1 from the quadrature table. The support package's Encoder block only accepts Arduino Mega pins, so it cannot be used on the ESP32.
- **Motor:** τ_cmd → V = (R/Kt)·τ_cmd → PWM duty |V|/12 on ENA, sign on IN1/IN2.
- **Serial (USB, 115200):** telemetry to the dashboard every 20 ms, commands from it.

**First run on the rig** (motor supply OFF first):
1. Wire it as in `params.m`; if the pins differ, edit them and run `make_models('M3')`.
2. Open `Furuta_M3_HIL.slx` → Hardware tab → set the COM port → **Build, Deploy & Start**. Close the model's serial monitor (only one program can use the port).
3. With the **pendulum hanging at rest**, reset the ESP32 (the encoders count from there: θ0 = 0, θ1 = π).
4. Run `furuta_dashboard`, Source = **ESP32**, port = the same COM. Turn the arm and the pendulum by hand: θ0 and θ1 must have the signs of the model (arm counter-clockwise from above = +, pendulum upright = 0). If one is reversed, flip `dir0` / `dir1` in `params.m` and rebuild.
5. Motor supply ON, press START with the e-stop in reach. If the arm pushes the wrong way at the KICK, flip `dirm`.

## Files

| File | What it is |
|---|---|
| `params.m` | CAD numbers, 130 rpm motor, hardware (sample time, encoders, pins) |
| `controllers.m` | M2 designs (sections 0–3), swing-up (4), Stateflow supervisor settings (5) |
| `Furuta_Controller_Lib.slx` | the shared controller block: state estimate, Stateflow supervisor, balance controllers, torque limit |
| `Furuta_M3_Sim.slx` | controller + encoders + motor + CAD Simscape plant (+ push input) |
| `Furuta_M3_HIL.slx` | controller + ESP32 I/O (encoders, L298N PWM/direction, e-stop pin, serial to the dashboard) |
| `M3_hybrid.m` | Milestone 3 tests and figures |
| `compare_sim_exp.m` | recorded rig runs vs the same test in simulation, metrics + repeatability |
| `furuta_dashboard.m` | dashboard + digital twin |
| `tools/make_models.m` | rebuilds every model (`make_models('M3')`: only the M3 ones) |
