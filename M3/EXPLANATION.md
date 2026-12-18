# Furuta Pendulum Project – Full Explanation (written for the 130 rpm motor; see the note below for V5.5)

This guide explains the whole project from zero: the physics, the CAD, the motor, every MATLAB file, the Simulink and Stateflow models, the ESP32 hardware-in-the-loop, and every result. The last sections list the assumptions and the questions the TA may ask, with answers.

All numbers are the ones this folder produced with the first (130 rpm) motor (`M1_model.m`, `M2_control.m`, `M3_hybrid.m`) or that were recorded on the rig on 2026-12-07 (`recordings/`). The short version is `README.md`; the dated history of every change is `CHANGELOG.md`.

> **Motor change, 2026-12-18 (V5.5).** The 130 rpm motor had gearbox play and was replaced by the **250 rpm** version of the same GA25-370 (34:1). The method in this guide is unchanged: same equations, same design procedure, same pole specifications and Bryson weights, same Stateflow supervisor. Only the numbers change, because `params.m` (`p.motor.rpm = 250`) now scales Ke, Kt (× 0.52), Jm (× 0.52²) and τmax (2.0 → 1.04 N·m). The current gains, margins, simulation and rig results are in `REPORT.md` (sections 3, 4, 6, 8, 9 and 11) and `README.md`; where this guide quotes 130 rpm numbers, re-running the scripts gives the 250 rpm ones.

---

## Contents

1. What the system is
2. The rig and the CAD model
3. Parameters (`params.m`)
4. The motor: model and measurement
5. Equations of motion (`furuta_eom.m`)
6. Linear model (`linear_model.m`), with and without the motor
7. Milestone 1 – checking the model (`M1_model.m`)
8. Milestone 2 – the three controllers (`controllers.m`, `M2_control.m`)
9. Milestone 3 – hybrid control: one controller block, Stateflow supervisor, swing-up
10. Milestone 3 – simulation (`Furuta_M3_Sim.slx`, `M3_hybrid.m`)
11. Milestone 3 – the real rig (`Furuta_M3_HIL.slx`, ESP32, dashboard)
12. Rig results
13. Assumptions and limitations
14. Likely TA questions, with answers
15. Main variables
16. References

---

## 1. What the system is

A **Furuta pendulum** (rotary inverted pendulum) has two moving parts:

- **The arm.** A DC motor turns it in a horizontal plane. Its angle is **θ0**.
- **The pendulum.** It hangs from the end of the arm and swings freely in the vertical plane perpendicular to the arm. Its angle is **θ1**.

There is **one input**, the motor torque **τ**, and **two measured outputs**, θ0 and θ1 (two encoders). One motor has to control two angles, so the system is **under-actuated**: you cannot push the pendulum directly, only move the arm under it.

The goal is to swing the pendulum up from hanging and keep it **upright** (θ1 = 0). Upright is an **unstable** equilibrium: without control the pendulum falls.

**Sign conventions** (the same as the TA's Sheet 2, Q4):

| Symbol | Meaning |
|---|---|
| θ0 | Arm angle, positive counter-clockwise seen from above |
| θ1 | Pendulum angle. **0 = upright**, π = hanging |
| τ | Motor torque on the arm [N·m] (in M2/M3: the torque command sent to the motor driver) |
| x | State = [θ0, θ0', θ1, θ1'] |

---

## 2. The rig and the CAD model

| Part | What it is |
|---|---|
| Base | MDF box; the motor stands vertical in a 3D-printed bracket |
| Arm | printed encoder holder on the motor shaft (brass coupler) |
| Pendulum | 5 mm **steel Allen key** (legs 118.15 × 33.4 mm) in a blue aluminium coupler on the encoder shaft |
| Motor | GA25-370, 12 V, 130 rpm, ~65:1 gearbox, with its own encoder (arm angle) |
| Pendulum encoder | 600 ppr optical, ×4 quadrature = 2400 counts/rev |
| Electronics | ESP32-WROOM + L298N driver, 12 V supply, hardware e-stop that cuts the 12 V |

### 2.1 From SolidWorks to `cad/furuta.urdf`

The CAD was exported from SolidWorks as a **URDF** (an XML file describing links = rigid bodies with mass, centre of mass and inertia, joined by joints). The export was broken: both joints were `fixed` with axis 0 0 0 (0 degrees of freedom). `tools/fix_urdf_v2.m` repaired it:

- **Joint axes** taken from the parts: θ0 is the brass coupler axis, θ1 the encoder bearing axis (89.99° apart).
- **Masses weighed** on a kitchen scale and spread over each part's CAD shape: arm 105 g (holder + brass coupler + screws 23 g, encoder 82 g), pendulum 33 g (Allen key 24 g, blue coupler 9 g).
- **The real Allen key is longer** than the CAD one (CAD 87.6 × 28.3 mm), so both legs are stretched to the measured lengths. 24 g over the stretched shape gives 7940 kg/m³, which is steel: the measurements agree with each other.
- **Clearance:** the hanging key would hit the box, so the motor bracket was raised 35 mm in the model (the height does not change the dynamics).

`fix_urdf_v2.m` needs the raw SolidWorks export, which is not in this folder; its result, `cad/furuta.urdf` with `cad/meshes/*.STL`, is.

### 2.2 The pendulum is bent

The Allen key's short leg lies along the pivot axis. So the pendulum is not a thin straight rod: it has a product of inertia **Iyz = 1.37e-5 kg·m²** (22 % of m1·L0·l1) and different moments about its axes. The model keeps these terms (section 5). For a thin rod they are 0 and the equations are exactly the TA ones. With them Simscape and our equations agree to 1e-5 rad; without them they were 1 rad apart.

---

## 3. Parameters (`params.m`)

`params.m` returns a structure `p`:

1. **Link numbers from the CAD** (`p.arm.*`, `p.pend.*`, `p.pivot`): mass, centre of mass, moments and products of inertia, each in its link's own frame. The Simscape model uses exactly these.
2. **The TA parameters**, computed from them:

| Parameter | Meaning | Value |
|---|---|---|
| m1 | pendulum mass | 33.0 g |
| l1 | pivot → pendulum centre of mass | 32.0 mm |
| L0 | motor axis → pendulum centre of mass, along the arm | 59.7 mm |
| J1 | pendulum inertia about its COM, about the pivot axis | 4.43e-5 kg·m² |
| J0 | arm inertia about the motor axis (parallel axis theorem) | 2.2e-5 kg·m² |
| τmax | torque limit we allow (80 % of the measured 2.5 N·m stall torque) | 2.0 N·m |

3. **The motor** (section 4), 4. **friction**, 5. **hardware** (sample time, encoder resolutions, pins, sign switches, start voltages).

Short names used in the equations:

| Name | Formula | Value |
|---|---|---|
| I0 | J0 + **Jm** + m1·L0² + Iyy (everything turning about the motor axis, including the motor rotor) | 0.0252 kg·m² |
| Jp | J1 + m1·l1² (pendulum about its pivot) | 7.80e-5 kg·m² |
| h | m1·L0·l1 + Iyz (arm–pendulum coupling) | 7.67e-5 kg·m² |
| Ja | m1·l1² + Ixx − Iyy (only in the nonlinear equations; = Jp for a thin rod) | 7.77e-5 kg·m² |

**Friction:**
- Pendulum bearing, **measured** (free swing from ~85°, 25 peaks): the amplitude drops by about the same amount every swing, which is **Coulomb friction ≈ 2.5e-4 N·m** (`p.b1c`). As an equivalent viscous value, b1 = 2·Jp/T = 7.3e-5 N·m·s/rad (`p.b1`, used in M1/M2). The Milestone 3 simulation uses the Coulomb value, because at swing-up speeds the viscous one takes ~3× too much energy.
- Arm bearing b0 = 0: the motor's back-EMF brakes the arm far more.

---

## 4. The motor: model and measurement

### 4.1 The model

Everything at the gearbox output shaft:

```
driver:  V = (R/Kt)·τ_cmd           limited to ±12 V
motor:   i = (V − Ke·θ0')/R          (Ohm's law with the back-EMF)
         τ = Kt·i = τ_cmd − b_m·θ0'  with b_m = Kt·Ke/R
```

The controller thinks in torque; the driver turns it into a voltage; the motor gives back that torque **minus a braking term** proportional to the arm speed (the back-EMF). The winding inductance is neglected (its time constant is far below the pendulum's).

### 4.2 The measured values

There is no datasheet for the 130 rpm version, so the motor was **measured on the rig** (`tools/motor_id/motor_id.ino` + `motor_id_fit.m`, recordings `recordings/motor_id_*.mat`):

| Constant | Value | How |
|---|---|---|
| R | 6.6 Ω | multimeter |
| Ke = Kt | 1.39 V·s/rad (N·m/A) | steady speed at several voltages |
| b_m = Kt·Ke/R | 0.29 N·m·s/rad | computed |
| Jm (rotor through the gearbox) | 2.5e-2 kg·m² | least-squares fit of a rig swing-up: θ0'' ≈ 39·u − 9·θ0' |
| Stall torque | ~2.5 N·m | |
| Top arm speed at 12 V | ~8 rad/s | |

- **The rotor dominates the arm.** Seen through the ~65:1 gearbox its inertia grows by 65² and is ~170× the printed arm, encoder and pendulum together. This is why the arm is slow and why the swing-up torques had to be large.
- The step tests first gave Jm = 1.0e-2; the rig swing-up showed the arm was 2.5× heavier. The M2 robustness check covers both (Jm × 0.4…1.3).
- **Start voltage:** the motor + L298N needs 2.9–3.6 V before the arm moves (static friction) and ~0.7 V to keep it moving. The ESP32 adds this (section 11.2).
- **On the rig, closed-loop braking is about 0.65·Ke**, although the steady-speed tests give Ke = 1.39 (likely the L298N's PWM). Only the M3 simulation uses this (`p.motor.kb`), to match the rig; all designs use the plain model and stay stable for b_m × 0.5…1.

---

## 5. Equations of motion (Lagrange) – `furuta_eom.m`

### 5.1 Energies

The pendulum's centre of mass moves with the arm (radius L0) and swings about the pivot (distance l1). Adding the kinetic energy of the arm, the rotor and the pendulum (translation + rotation) and the potential energy of the pendulum gives

```
T = ½·(I0 + Ja·sin²θ1)·θ0'²  +  h·cos θ1·θ0'·θ1'  +  ½·Jp·θ1'²
V = m1·g·l1·cos θ1           (largest upright)
```

### 5.2 Lagrange's equations

For each angle q: d/dt(∂L/∂q') − ∂L/∂q = generalised force (τ − b0·θ0' for θ0, −b1·θ1' for θ1), with L = T − V:

```
(I0 + Ja·sin²θ1)·θ0'' + h·cos θ1·θ1'' = τ + h·sin θ1·θ1'² − 2·Ja·sin θ1·cos θ1·θ0'·θ1' − b0·θ0'
h·cos θ1·θ0''         + Jp·θ1''        = Ja·sin θ1·cos θ1·θ0'² + m1·g·l1·sin θ1 − b1·θ1'
```

In matrix form **M(θ1)·[θ0''; θ1''] = rhs**. `furuta_eom.m` builds M and rhs and solves the 2×2 system (`acc = M \ rhs`); `ode45` integrates it. For a thin rod, Ja = Jp, Iyy = Iyz = 0, and these are the TA's equations.

---

## 6. Linear model (TA model) – `linear_model.m`

### 6.1 About upright

With sin θ1 ≈ θ1, cos θ1 ≈ 1 and products of speeds ≈ 0:

```
I0·θ0'' + h·θ1''               = τ
h·θ0''  + Jp·θ1'' − m1·g·l1·θ1 = 0
```

Multiply by the inverse of [I0 h; h Jp] (determinant Δ = I0·Jp − h²):

```
θ0'' = a23·θ1 + b2·τ        a23 = −h·m1·g·l1/Δ = −0.406     b2 =  Jp/Δ = 39.9
θ1'' = a43·θ1 + b4·τ        a43 =  I0·m1·g·l1/Δ = 133.0     b4 = −h/Δ  = −39.2
```

```
x = [θ0; θ0'; θ1; θ1']   x' = A·x + B·τ   y = C·x

A = [0 1  0   0        B = [0     C = [1 0 0 0
     0 0 a23  0             b2         0 0 1 0]
     0 0  0   1             0
     0 0 a43  0]            b4]
```

C picks θ0 and θ1: the two encoders. The measured bearing friction b1 adds small terms in the θ1' column (A(2,4) = 0.003, A(4,4) = −0.94).

**About the TA slide:** its b2 and b4 are right; its a23 and a43 do not follow from its own equations. Inverting [I0 h; h Jp] gives the expressions above.

### 6.2 Eigenvalues

| Equilibrium | Without the motor | With the motor (M2, M3) |
|---|---|---|
| Upright (θ1 = 0) | 0, 0, **+11.1**, −12.0 | 0, −12.3, −11.3, **+11.1** → unstable |
| Hanging (θ1 = π: h and the gravity term change sign) | 0, 0, −0.47 ± 11.5j | 0, −11.7, −0.48 ± 11.5j → stable, the swing dies out slowly |

- **+11.1 rad/s**: the falling pendulum. A small lean grows like e^(11.1·t), time constant 90 ms.
- **0, 0** (no motor): nothing pulls the arm to a particular angle, so it is a double integrator.
- **With the motor** τ = τ_cmd − b_m·θ0', so A gets −B·b_m in its θ0' column (B is unchanged). One arm pole moves from 0 to **−12.3**: the arm speed, braked by the back-EMF (b_m/I0 ≈ 12 1/s). The arm angle pole stays at 0.

All three controllers are designed on the model **with the motor**.

---

## 7. Milestone 1 – checking the model (`M1_model.m`)

**The Simscape plant** (subsystem *Furuta pendulum (Simscape)*, the same in every model) does not use our equations. It is built from the CAD: a *World* frame, the base mesh, a *Revolute Joint* for θ0 (torque from the input), the arm body (`L1.STL` with the inertia from `p.arm.*`), a *Motor rotor (Jm)* inertia on the motor shaft, a *Rigid Transform* to the pivot, a *Revolute Joint* for θ1 (no actuation, bearing friction b1) and the pendulum body (`L2.STL`, `p.pend.*`). Simscape derives the equations of motion itself, so agreement with `furuta_eom.m` checks our derivation.

| Test | Result |
|---|---|
| Open-loop poles (upright) | 0, 0, +11.1, −12.0 rad/s: unstable |
| Test 1: free swing, 30° from hanging, 4 s: Simscape vs `furuta_eom.m` | max difference **8.2e-6 rad** |
| Test 2: fall from 2° off upright, 0.4 s: Simscape vs equations vs linear model | equations **1.1e-5 rad**; the linear model follows while the angle is small, then drifts |
| Controllability / observability | rank 4 / rank 4 |

Figures: `figures/M1_test1_hanging_swing.png`, `figures/M1_test2_upright_fall.png`.

![Test 1 – free swing about hanging](figures/M1_test1_hanging_swing.png)

![Test 2 – falling from 2° off upright](figures/M1_test2_upright_fall.png)

---

## 8. Milestone 2 – the three controllers

Each design follows the standard procedure of the project description: physical system (2–4) → requirements (8.1) → model (5–6) → design (8.2–8.4) → verify in simulation (8.5–8.6) → test on the rig (12).

### 8.1 Requirements (`c.req` in `controllers.m`)

Test: the pendulum released 10° from upright, and a tap on the upright pendulum.

| # | Requirement | Why |
|---|---|---|
| R1 | θ1 settles (2 % band, ±0.2°) in **< 1 s** | recover quickly |
| R2 | dominant closed-loop poles **ζ ≥ 0.7** | little ringing |
| R3 | **phase margin ≥ 45°** (loop broken at the motor input) | tolerate model errors and delays |
| R4 | **\|τ\| ≤ 2.0 N·m** (brief saturation allowed) | the motor limit we chose |
| R5 | arm within **±35°** and back to 0 | cable and space; with the heavy rotor and the 12 V limit every design needs 29–31° |

### 8.2 Cascade PID

With the motor, the pendulum angle responds to the torque command as

```
θ1/τ_cmd = b4·s / (s³ + a2·s² + a1·s + a0),   a2 = b_m·b2,  a1 = −a43,  a0 = −b_m·m1·g·l1/Δ
```

A PID on θ1 alone (τ = Kp·θ1 + Ki·∫θ1 + Kd·θ1') gives a closed-loop polynomial s³ + (a2 − b4·Kd)s² + (a1 − b4·Kp)s + (a0 − b4·Ki): choose 3 poles, match coefficients. But it **never sees θ0**, so the arm drifts away (R5 fails).

So an **outer arm loop** leans the pendulum reference to bring the arm home (cascade):

```
θ1_ref = Ka·θ0 + Kb·θ0'
e      = θ1 − θ1_ref
τ      = Kp·e + Ki·∫e + Kd·θ1'
```

The closed loop has 5 poles (4 states + the integral). Adding the outer loop moves the inner poles, so all 5 gains are solved together (`fsolve` on the 5 polynomial coefficients):

- **−10 ± 10j** (ζ = 0.707, ωn = 14 rad/s, faster than the 11.1 rad/s instability) and **−12.3**, the motor's own pole, left in place (moving it means fighting the motor: bigger gains, less phase margin);
- **−2.5 ± 2.5j** for the arm (ζ = 0.707, arm back in ~1.6 s).

**Kp = 22.9, Ki = 119, Kd = 1.08, Ka = −0.049, Kb = −0.019.**

### 8.3 Pole placement

τ = −K·x with all 4 states, poles **−5 ± 5j** (dominant, ζ = 0.707, settling ≈ 4/5 = 0.8 s), **−15** and **−12.3** (the motor pole, left in place). `K = place(A, B, poles)` = **[−1.75 −0.91 −18.7 −1.56]**.

### 8.4 LQR

K minimises J = ∫(xᵀQx + R·τ²)dt. Weights from **Bryson's rule** (weight = 1/(largest acceptable value)²):

| What | Largest acceptable | Weight |
|---|---|---|
| θ0 | 20° | Q11 = 8.2 |
| θ1 | 10° | Q33 = 32.8 |
| θ1' | 100 °/s | Q44 = 0.33 |
| τ | 2.0 N·m | R = 0.25 |

**K = [−5.73 −2.16 −43.3 −3.67]**, closed-loop poles −47.9, −10.1, −6.22 ± 4.90j (ζ = 0.79). The pendulum-speed weight makes it robust: without it, a 20 % longer l1 destabilised it.

### 8.5 Margins and robustness (`M2_control.m` sections 4 and 9)

Because the open loop is unstable, the gain can be raised without limit; the gain margin is how much it may **drop** before instability.

| Controller | Gain may drop by | Phase margin | Delay margin | Stable plants (of 36) |
|---|---|---|---|---|
| Cascade PID | 6.9 dB | **51.4°** | 38 ms | 36 |
| Pole placement | 6.4 dB | **57.7°** | 46 ms | 36 |
| LQR | 12.4 dB | **78.2°** | 24 ms | 36 |

The 36 plants: m1 × 0.8/1/1.2, l1 × 0.8/1/1.2, Jm × 0.4/0.7/1/1.3 (the two measured estimates), gains fixed. The smallest delay margin, 24 ms, is 12× the 2 ms sample time of the ESP32.

![Margins](figures/M2_margins.png)

### 8.6 Simulation tests (`Furuta_ClosedLoop.slx`: controllers → torque limit → motor → CAD Simscape plant)

**Test A, released 10° from upright:**

| | Settling | Overshoot | Max arm | Peak / RMS τ | Saturated | Peak V |
|---|---|---|---|---|---|---|
| Cascade PID | 0.99 s | 83 % | 30.1° | 2.0 / 0.36 N·m | 0.8 % | 12 |
| Pole placement | 0.98 s | 62 % | 31.0° | 2.0 / 0.29 N·m | 0.8 % | 12 |
| LQR | 0.91 s | 66 % | 28.5° | 2.0 / 0.34 N·m | 0.8 % | 12 |

**Test B, tap on the upright pendulum** (impulse 1e-4 N·m·s): peak θ1 3.2° / 3.9° / 4.2°, settled in 1.29 / 0.92 / 0.81 s (PID / PP / LQR).

**Requirements:** all three controllers meet **R1–R5**.

How to read it:
- The **overshoot** is large because the pendulum has to lean the other way for a moment to bring the arm back. It is a property of under-actuated balancing, not poor damping (all ζ ≥ 0.7).
- The 10° release needs the full 2.0 N·m and 12 V for a moment: with the heavy rotor, the motor is close to its limits. That is also why R5 had to be 35°.
- Full metric tables (rise, peak time, IAE, ISE, ITAE, …): `figures/M2_results.csv`, `figures/M2_results_disturbance.csv`.

![Test A – the three controllers](figures/M2_controller_comparison.png)

![Test B – tap on the pendulum](figures/M2_disturbance.png)

`demo_balance.m` shows the same on the 3D model: one section per controller, released 20° from upright, played in real time in the Multibody Explorer.

---

## 9. Milestone 3 – hybrid control

### 9.1 One controller block, in simulation and on the ESP32

`Furuta_Controller_Lib.slx` holds one library block, **Furuta controller**. Both `Furuta_M3_Sim.slx` and `Furuta_M3_HIL.slx` use it, so what is simulated is exactly what runs on the ESP32. It runs every **2 ms (500 Hz)**.

| Part | What it does |
|---|---|
| In | the two encoder angles (θ1 = π hanging, because the rig is switched on hanging), start, e-stop, ctrl (1 PID, 2 PP, 3 LQR) |
| 1) State estimate | encoders give angles only. Speed = difference of the angle over one sample, low-pass filtered at 25 Hz. θ1 wrapped to [−π, π) |
| 2) Supervisor (Stateflow) | picks the mode and computes the swing-up torque (9.2) |
| 3) Balance controllers | the M2 PID / PP / LQR, in an **enabled subsystem** that runs only in BALANCE, so the PID integral restarts at every catch. They act on the error from the arm angle held at the catch, θ0_ref, which then decays to 0 (time constant 2 s) |
| 4) Pick torque | balance torque in BALANCE, else the supervisor's |
| 5) Torque limit | keeps τ_cmd − b_m·θ0' (the torque the arm feels) within ±2.0 N·m |
| Out | τ_cmd, mode (0 IDLE, 1 SWING_UP, 2 BALANCE, 3 SAFE), state estimate |

### 9.2 The Stateflow supervisor (hybrid states)

```
IDLE ──[start && ~estop]──► RUN ┌ SWING_UP ┌ KICK ──after(0.2 s)──► PUMP ┐
  ▲ ◄────────[~start]─────────  │          └─────────────────────────────┘
  │                             │     │ [|θ1| < 20° && |θ1'| < 4 rad/s]   ▲ [|θ1| > 45°]
  │                             │     ▼                                   │
  │                             └ BALANCE ────────────────────────────────┘
  │                              │ [estop || |θ0| > 180°]   (checked first)
  └──[~estop && ~start]── SAFE ◄─┘                          IDLE ──[estop]──► SAFE
```

| State | mode | Torque |
|---|---|---|
| IDLE | 0 | 0, waiting for START |
| SWING_UP / KICK | 1 | 0.5 N·m for 0.2 s: a pendulum hanging at rest has no swing to pump |
| SWING_UP / PUMP | 1 | energy pumping (9.3) |
| BALANCE | 2 | the M2 controller chosen by ctrl |
| SAFE | 3 | 0, motor off, until the e-stop is released and STOP is pressed |

- **Capture guard** on the angle **and the rate**: |θ1| < 20° and |θ1'| < 4 rad/s. A faster pendulum makes the arm hit the motor's ~8 rad/s top speed while catching, and it is lost (seen on the rig).
- **Safety fallback:** e-stop, or the arm beyond ±180° (soft limit; the pendulum encoder cable rides on the arm) → SAFE. This transition is checked before any other. A pendulum that falls past 45° goes back to PUMP and is swung up again.
- The e-stop button itself cuts the 12 V (hardware). The ESP32 pin only tells the supervisor, and a broken wire reads as e-stop (fails safe).

### 9.3 Swing-up by energy pumping (Åström–Furuta)

The pendulum's energy, 0 at rest upright and −2·m1·g·l1 at rest hanging:

```
E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1)
```

From the equations of motion, dE/dt ≈ −h·cos θ1·θ1'·θ0''. So pushing the arm with τ ∝ (E − E_ref)·θ1'·cos θ1 adds energy every swing until E reaches E_ref. The law in PUMP:

```
τ = sat( kE·(E − E_ref)·θ1'·cos θ1 − kp0·θ0 − kd·θ0' , ±1.5 N·m ) + ½·b_m·θ0'
```

| Setting | Value | Why |
|---|---|---|
| kE | 30 | pumping gain; the heavy arm needs a strong push |
| E_ref | 0.03·m1·g·l1 | slightly above upright (the pendulum arrives at ~2.8 rad/s), so friction cannot stop it just short. 0.30 made it spin over the top at 8–9 rad/s on the rig, never slow enough to catch |
| kp0, kd | 0.3, 0.03 | pull the arm back to 0 and damp it while swinging |
| ±1.5 N·m | pump limit | |
| ½·b_m·θ0' | back-EMF compensation | the motor brakes the arm; cancelling **half** of it helps the pump. Full cancelling was positive feedback on the arm speed when the real braking is weaker, and the arm ran away on the rig |

All settings: `controllers.m`, section 5.

---

## 10. Milestone 3 – simulation (`Furuta_M3_Sim.slx`, `M3_hybrid.m`)

`Furuta_M3_Sim.slx` = the controller block + **encoders** (angles rounded to whole counts, sampled every 2 ms) + the **motor with the ESP32's actuator chain** + the CAD **Simscape plant** + a push input on the pendulum. To match the rig, three things are in the simulated motor and plant (M3 simulation only; M1/M2 and the controllers are unchanged):

1. the ESP32's actuator chain: motor off below 0.05 V, start voltage 3.3 V (arm still) / 0.7 V (arm moving), plus the motor's own friction voltage 0.7 V;
2. the pendulum bearing as Coulomb friction 2.5e-4 N·m;
3. back-EMF braking 0.65·Ke, as fitted on the rig.

With these the simulation **matches the rig**: catch at 1.70 s in simulation vs 1.78 s on the rig, and with E_ref = 0.30 both spin over the top (8.1 vs 8.6 rad/s) (`figures/M3_rig_vs_sim.png`).

**Test** (`M3_hybrid.m`): start hanging at rest, push on the pendulum at 8 s (0.005 N·m for 50 ms = a 3.2 rad/s kick).

| ctrl | Caught at | Max arm while swinging | Push: peak θ1 | Recovered (±2°) | Balancing at end |
|---|---|---|---|---|---|
| Cascade PID | 1.70 s | 116° | 9.6° | 2.4 s | yes |
| Pole placement | 1.70 s | 91° | 9.5° | 3.8 s | yes |
| LQR | 1.70 s | 91° | 13.2° | 4.0 s | yes |

- **E-stop** while balancing → SAFE at once, τ = 0 (`figures/M3_estop.png`).
- **Soft limit**, tested with the limit set to 30°: SAFE at 0.44 s, motor off.
- Robustness of the swing-up: caught for Jm × 0.4 and × 0.7 (at 4.5 and 3.3 s), **not** for Jm × 1.3 (the arm passes 180° → SAFE).

![Swing-up, catch, balance, push](figures/M3_swingup_push.png)

![E-stop](figures/M3_estop.png)

![Simulation vs rig](figures/M3_rig_vs_sim.png)

---

## 11. Milestone 3 – the real rig

### 11.1 Wiring (`WIRING.md`, `params.m` section 5)

| Signal | ESP32 pin |
|---|---|
| Arm encoder A, B | 32, 33 |
| Pendulum encoder A, B | 25, 26 |
| L298N ENA (PWM), IN1, IN2 | 27, 18, 19 |
| E-stop contact to GND | 13 |

Encoder and motor signs were checked by hand on the rig: `dir0 = dir1 = dirm = −1`.

### 11.2 `Furuta_M3_HIL.slx` (compiled for ESP32-WROOM)

| Part | What it does |
|---|---|
| Encoders | our own ×4 quadrature decoder: an interrupt on every edge of A and B adds ±1 from the quadrature table (the support package's Encoder block only accepts Arduino Mega pins). Counts → rad; +π on the pendulum (switched on hanging) |
| Commands | Serial Receive from the dashboard (0xA5, flags: bit 0 start, bit 1 e-stop, ctrl) + the e-stop pin |
| Controller | the library block of 9.1 |
| Actuator | V = (R/Kt)·τ_cmd → off below 0.05 V → \|V\| + start voltage (3.3 V still / 0.7 V moving) → PWM duty on ENA, sign on IN1/IN2 |
| Telemetry | 0xAA 0x55 + 4 singles [θ0, θ1, u, mode] every 20 ms over USB (115200 baud) |

### 11.3 Dashboard + digital twin (`furuta_dashboard.m`)

One window: a **3D twin** from our CAD meshes moved by the measured θ0 and θ1, live plots of θ1, θ0 and u, the **active hybrid state** as a coloured lamp, buttons START / STOP / E-STOP / PUSH (simulation) / RECORD and a controller menu. **Source = Simulation** runs `Furuta_M3_Sim.slx` in real time; **Source = ESP32** talks to the board over the COM port.

### 11.4 Running it

1. Motor supply OFF. Open `Furuta_M3_HIL.slx` → Hardware tab → set the COM port → **Build, Deploy & Start**.
2. **Pendulum hanging still, arm centred**, reset the ESP32 (the encoders count from there).
3. `furuta_dashboard`, Source = ESP32, same COM port. Turn the arm and pendulum by hand: the twin must follow.
4. Motor supply ON, e-stop in reach, pick the controller, START.

---

## 12. Rig results (2026-12-07)

### 12.1 Swing-up + balance

20 s runs from hanging at rest, stopped with STOP. Balance numbers from 1 s after the catch.

| Controller | Caught at | θ1 rms / max | Arm range | u rms / max |
|---|---|---|---|---|
| Cascade PID | 1.86 s | 2.9° / 7.5° | −14…+30° | 1.6 / 2.7 N·m |
| Pole placement | 1.32 s | 3.1° / 8.7° | −13…+45° | 1.5 / 3.0 N·m |
| LQR | 1.78 s | 4.0° / 12.5° | −26…+39° | 1.6 / 3.1 N·m |

All three swing up in under 2 s and balance until stopped. On the rig the balance wobbles by a few degrees all the time (encoder steps, the speed filter, the motor's friction and start voltage), which the linear design does not have.

![Rig, PID](figures/rig_balance_pid.png)

![Rig, pole placement](figures/rig_balance_pp.png)

![Rig, LQR](figures/rig_balance_lqr.png)

### 12.2 Push tests

30 s, taps by hand on the pendulum tip (strength not controlled, one run per controller).

| Controller | First catch | Knocked over | Caught again | Balancing at end |
|---|---|---|---|---|
| Cascade PID | 1.88 s | once (10.9 s) | after 1.9 s | yes |
| Pole placement | 1.34 s | twice (13.9 s, 19.0 s) | after 0.4 s; the second time the arm passed 180° → SAFE | no (motor off, as designed) |
| LQR | 2.30 s | once (9.4 s) | after 0.5 s | yes |

- Taps that only leaned the pendulum were absorbed: up to ~19° (LQR) and ~17° (pole placement).
- Every fall was swung up and caught again, except pole placement's second one. There the arm was already at +120°, the arm centring kp0 was too weak, and the re-swing took it past the 180° soft limit, which switched the motor off. **The safety fallback worked as designed.**
- Hand taps vary and there is one run per controller, so the differences between controllers are indications, not a ranking.

![Push test, PID](figures/rig_push_pid.png)

![Push test, pole placement](figures/rig_push_pp.png)

![Push test, LQR](figures/rig_push_lqr.png)

---

## 13. Assumptions and limitations (say these before the TA asks)

1. **Masses are weighed, inertias are not.** Each part's weighed mass is spread evenly over its CAD shape; the encoder's inside is not uniform.
2. **The motor model is a simple DC motor** with measured R and Ke; inductance and gearbox backlash are neglected. The rotor inertia Jm was fitted on the rig (two methods gave 1.0e-2 and 2.5e-2); M2 robustness covers both.
3. **Closed-loop back-EMF braking on the rig is ~0.65·Ke** although the steady-speed tests give 1.39 (cause unknown, likely the L298N's PWM). Only the M3 simulation uses it.
4. **The controllers are linear designs** about upright; large angles are handled by the swing-up.
5. **Speeds are estimated** from the encoder angles (difference + 25 Hz filter), not measured. A Kalman observer would be the next step.
6. **The motor's top speed (~8 rad/s at 12 V) is the main limit**: it is why catches must be slow and why the arm needs up to ±35° while balancing.
7. **Known weakness:** after a fall, the swing-up starts from wherever the arm is. If it is already far off centre, the arm can reach the 180° limit (→ SAFE).
8. **Rig tests:** one run per controller, hand taps of uncontrolled strength.

---

## 14. Likely TA questions, with answers

**Q: Why is upright unstable?**
a43 > 0 gives a pole at +11.1 rad/s. Physically, once the pendulum leans, gravity pulls it further.

**Q: Why are your a23 and a43 different from the slide?**
Invert [I0 h; h Jp]: (1/Δ)·[Jp −h; −h I0]. The θ1 column gives a23 = −h·m1·g·l1/Δ and a43 = I0·m1·g·l1/Δ. The slide's b2 = Jp/Δ and b4 = −h/Δ agree with this.

**Q: Why are there extra terms (Iyz, Ja) in your model?**
The pendulum is a bent Allen key, not a thin rod. Its short leg lies along the pivot axis, which adds a product of inertia to the coupling h. Without these terms Simscape and our equations were 1 rad apart; with them 1e-5 rad. For a thin rod they are 0 and the model is the TA's.

**Q: How do you know your equations are right?**
Simscape builds its own equations from the CAD bodies and joints. Ours reproduce it to 8e-6 rad (free swing) and 1.1e-5 rad (fall from upright).

**Q: How did you get the motor constants?**
Measured on the rig: R with a multimeter, Ke from steady speed at several voltages, Jm from a least-squares fit of a recorded swing-up. b_m = Kt·Ke/R = 0.29 N·m·s/rad.

**Q: Why does the motor matter so much?**
The back-EMF brakes the arm (pole at −12.3 instead of 0), and the rotor through the 65:1 gearbox makes the arm ~170× heavier than the printed parts. Designs made without the motor were unstable on it. All designs use the model with the motor.

**Q: Why the cascade PID?**
A PID on θ1 alone never sees θ0, so the arm drifts (R5 fails). The outer loop leans the pendulum reference (θ1_ref = Ka·θ0 + Kb·θ0') to bring the arm home. All 5 poles are placed together because the outer loop moves the inner poles.

**Q: Why did you choose those poles?**
PID: −10 ± 10j (faster than the 11.1 rad/s instability, ζ = 0.707), the motor pole −12.3 left in place, and −2.5 ± 2.5j for the arm. Pole placement: −5 ± 5j dominant (settling ≈ 0.8 s), −15 and −12.3 fast. Moving the motor pole means fighting the motor: bigger gains and less phase margin.

**Q: What is Bryson's rule?**
Normalise each variable by its largest acceptable value: Qii = 1/xi,max², R = 1/umax². Then a full-size error in any variable costs the same.

**Q: What are the margins?**
Broken at the motor input: PM 51° / 58° / 78° (PID / PP / LQR). The open loop is unstable, so the gain margin is a lower limit: the gain may drop by 6.9 / 6.4 / 12.4 dB.

**Q: Why such large overshoot?**
To bring the arm back, the pendulum must first lean the other way. That is under-actuated balancing, not poor damping: all ζ ≥ 0.7.

**Q: How does the swing-up work?**
Energy pumping: E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1). Pushing the arm with τ ∝ (E − E_ref)·θ1'·cos θ1 makes dE/dt ≥ 0 until E = E_ref. Within 20° of upright and slower than 4 rad/s, the supervisor switches to the balance controller.

**Q: Why is the catch condition on the speed too?**
On the rig the pendulum once arrived at ~6 rad/s. Catching it pushed the arm to the motor's top speed and it was lost. Below 4 rad/s the catch is reliable.

**Q: Why only half the back-EMF cancelled during the swing?**
Full cancelling assumes the real braking equals the model's. On the rig it is weaker, so full cancelling became positive feedback on the arm speed and the arm ran away to 180°.

**Q: How are the speeds obtained?**
The encoders give angles only. The speed is the difference of the angle over one 2 ms sample, low-pass filtered at 25 Hz.

**Q: What happens on an e-stop?**
The button cuts the 12 V directly (hardware). The ESP32 pin also tells the supervisor, which goes to SAFE (τ = 0) and stays there until the e-stop is released and STOP is pressed. A broken wire reads as e-stop.

**Q: Why does the simulation have extra friction terms that the design model doesn't?**
To match the rig: the ESP32's start voltage, the motor's friction voltage, Coulomb bearing friction and the measured braking. With them the simulated catch time (1.70 s) matches the rig (1.78 s). The controllers are still designed on the simple linear model, and they work on both.

**Q: Why did pole placement end in SAFE in the push test?**
It was knocked over a second time with the arm already at +120°. The swing-up starts from wherever the arm is, and its arm centring was too weak, so the arm passed the 180° soft limit. The supervisor switched the motor off as designed. A stronger arm centring when the arm is far off would fix it.

**Q: Is the controller on the ESP32 the same as in simulation?**
Yes: both models use the same library block, `Furuta_Controller_Lib/Furuta controller`.

---

## 15. Main variables

**Workspace** (`setup_workspace.m`, runs when a model is opened):

| Variable | What it is |
|---|---|
| `p` | all physical parameters (`params.m`) |
| `c` | all controller designs (`controllers.m`) |
| `x0`, `tau_in`, `ctrl` | M1/M2 models: initial state, open-loop torque, controller (1 PID, 2 PP, 3 LQR) |
| `sup` | supervisor settings = `c.sup` |
| `hw` | hardware settings = `p.hw` (sample time, encoders, pins, start voltages) |
| `x0_m3` | M3 start: hanging at rest [0; 0; π; 0] |
| `cmd_start`, `cmd_estop` | operator commands (the dashboard changes them live) |
| `push` | push on the pendulum: amplitude [N·m], start time, duration |

**`p`** (selected): `p.m1, p.l1, p.L0, p.J1, p.J0` (TA parameters), `p.I0, p.Jp, p.h, p.Ja` (short names, section 3), `p.tau_max` = 2.0, `p.motor.R/Ke/Kt/b/Jm`, `p.motor.kb` = 0.65 and `p.motor.Vc` = 0.7 V (M3 simulation only), `p.b1` = 7.3e-5, `p.b1c` = 2.5e-4, `p.hw.Ts` = 2 ms, `p.hw.cpr0/cpr1` (counts/rev), `p.hw.fc` = 25 Hz, `p.hw.pin.*`, `p.hw.dir0/dir1/dirm`, `p.hw.V0` = 3.3 V, `p.hw.V0k` = 0.7 V, `p.hw.wmove` = 0.5 rad/s, `p.hw.Vmin` = 0.05 V.

**`c`**: `c.req` (R1–R5), `c.pid.Kp/Ki/Kd/Ka/Kb` (+ `Kx`, `Cz`: the same law as state feedback), `c.pp.K`, `c.lqr.Q/R/K`, `c.sup.*` (kE, E_ref, tau_swing, kp0, kd, b_m, catch_angle, catch_rate, release_angle, arm_limit, kick_tau, kick_time, T_return).

**Logged signals** (`out = sim(...)`): `out.x` (state), `out.u` (torque), `out.V` (motor voltage), `out.mode` (M3).

**Rig recordings** (`recordings/rig_*.mat`): matrix `D`, one row every 20 ms, columns [θ0, θ1, u, mode].

---

## 16. References

**Course material**
- [1] MCT411 / MCT413s / MCT414, *Furuta Pendulum – Major Task Project Description*, Mechatronics Engineering Department, Faculty of Engineering, Ain Shams University, Fall 2026.
- [2] MCT414 Modern Control, *Sheet 2, Question 4* (TA tutorial slides): Lagrange derivation and state-space model of the Furuta pendulum. Our state order, sign conventions and model structure follow it; our a23 and a43 are corrected (section 6.1).

**Theory**
- [3] A. E. Bryson and Y.-C. Ho, *Applied Optimal Control*, Hemisphere, 1975. Bryson's rule (section 8.4).
- [4] K. Ogata, *Modern Control Engineering*, 5th ed., Prentice Hall, 2010. State space, controllability, observability, pole placement.
- [5] G. F. Franklin, J. D. Powell and A. Emami-Naeini, *Feedback Control of Dynamic Systems*, 8th ed., Pearson, 2019. PID design, stability margins, LQR.
- [6] B. S. Cazzolato and Z. Prime, "On the Dynamics of the Furuta Pendulum," *Journal of Control Science and Engineering*, vol. 2011, Article ID 528341, 2011. The nonlinear Furuta model with general link inertias, which our bent-pendulum terms follow (section 5).
- [7] K. J. Åström and K. Furuta, "Swinging up a pendulum by energy control," *Automatica*, vol. 36, no. 2, pp. 287–295, 2000. The energy-based swing-up (section 9.3).

**Hardware and software**
- [8] The MathWorks, *MATLAB, Simulink, Simscape Multibody, Stateflow, Control System Toolbox and Simulink Support Package for Arduino Hardware documentation*. Functions used include `place`, `lqr`, `allmargin`, `damp`, `ctrb`, `obsv`, `fsolve`, `smimport`.
- [9] ROS, *SolidWorks to URDF Exporter* (sw_urdf_exporter). Used to export our CAD, which we corrected (section 2.1).
