# Furuta Pendulum – Milestone 3: Hybrid Control, Hardware-in-the-Loop and Digital Twin

**Technical report – Milestone 3 (Phase 3, final submission)**
MCT411 / MCT413s / MCT414 Modern Control – Fall 2026 · Mechatronics Engineering Department, Faculty of Engineering, Ain Shams University

Team: **[team number / name]** · Section: **[section]** · Date: 18 December 2026

---

## Abstract

Milestones 1 and 2 (submitted 20 November 2026) gave the nonlinear and linear Furuta model and three balance controllers: cascade PID, pole placement and LQR. This report covers **Milestone 3**: turning those controllers into a complete hybrid system that runs on the real pendulum.

- **Rig identification.** The motor, bearing friction and driver dead zone were measured on our own rig. The models used in this milestone include them.
- **Motor change.** The first 130 rpm gearmotor had gearbox play that made every controller shake. It was replaced by the 250 rpm version of the same motor (34:1). The model, the gains and the swing-up were re-derived for it from `params.m`.
- **Swing-up.** An energy-based controller swings the pendulum up from hanging at rest.
- **Hybrid supervisor.** A Stateflow chart (IDLE / SWING_UP / BALANCE / SAFE) catches the pendulum inside a capture region on $\theta_1$ and $\dot\theta_1$, hands over to the selected balance controller, swings up again after a fall, and goes to SAFE on an e-stop or the arm soft limit.
- **Hardware-in-the-loop.** The same Simulink controller block, chart included, runs on an ESP32 at 500 Hz. All three controllers swing the real pendulum up (catch 1.2–2.0 s after START) and balance it; pole placement holds θ1 within 0.85° rms.
- **Dashboard and twin.** A MATLAB dashboard shows θ0, θ1, u and the active state, with START / STOP / E-STOP, and a 3D digital twin moved by the measured encoder angles.
- **Simulation vs experiment.** The rig and the simulation are overlaid for the swing-up, the balance and a push. The swing-up and catch agree well, and the balance differences are explained.

---

## Contents

1. Team contribution log
2. Scope and notation
3. Starting point from Milestones 1–2
4. The rig and its safety features
5. Milestone 3 requirements and design procedure
6. Swing-up controller
7. Hybrid control architecture (Stateflow)
8. Balance controllers retuned on the hardware
9. Simulation of the hybrid system
10. Hardware-in-the-loop implementation, dashboard and digital twin
11. Experimental results and simulation vs experiment
12. Limitations and future work
13. Conclusion
14. References

---

## 1. Team contribution log

*Mandatory section (project description §7). Eight members; roles follow the suggested distribution in §3 of the project description, applied to the Milestone 3 work.*

| # | Member (name, ID) | Role in Milestone 3 | Main contributions | Share |
|---|---|---|---|---|
| 1 | [Name 1, ID] | Team lead & system integration | integrating the controller library with the HIL model, ESP32 builds and flashing, final rig tests | [ %] |
| 2 | [Name 2, ID] | Hybrid supervisor (Stateflow) | IDLE / SWING_UP / BALANCE / SAFE chart, capture region and release guards, safety transitions | [ %] |
| 3 | [Name 3, ID] | Swing-up controller | energy-based pumping law, kick, $E_{ref}$ and back-EMF compensation tuning in simulation and on the rig | [ %] |
| 4 | [Name 4, ID] | Balance controllers on hardware | PID / PP / LQR on the rig, LQR retuning against vibration (R × 8), margins and robustness re-check | [ %] |
| 5 | [Name 5, ID] | Embedded HIL interface | quadrature encoder decoding, actuator chain (dead zone, start voltage), serial commands and telemetry | [ %] |
| 6 | [Name 6, ID] | Dashboard & digital twin | `furuta_dashboard.m`: live plots, state lamp, buttons, recording, 3D twin from the CAD meshes | [ %] |
| 7 | [Name 7, ID] | Mechanical rig, wiring & safety | rig build, motor and encoder mounting, L298N wiring, hardware e-stop, motor identification runs | [ %] |
| 8 | [Name 8, ID] | Experiments, analysis & documentation | rig recordings, metrics, simulation vs experiment overlays, this report, demo video | [ %] |

**Dated log (Milestone 3)**

| Date | Work | Who |
|---|---|---|
| 2026-11-20 | Milestones 1 & 2 submitted (model, stability analysis, three balance controllers) | all |
| 2026-12-04 | Stateflow supervisor, energy swing-up, shared controller library, first ESP32 HIL model, dashboard | [#] |
| 2026-12-06 | Rig wired; encoder and motor directions checked; hardware e-stop | [#] |
| 2026-12-07 | Motor identified on the rig; first swing-up and balance on hardware; all three controllers balance; first push tests | [#] |
| 2026-12-13 | Vibration reduction after TA feedback: speed filter, start-voltage ramp, softer LQR | [#] |
| 2026-12-18 | LQR retuned (R × 8, arm 40°); push tests; gearbox play found → motor changed to 250 rpm (34:1), gains and swing-up re-derived, all three controllers re-tested; simulation vs rig comparison; this report | [#] |

---

## 2. Scope and notation

This report documents only the **Milestone 3** work. The derivation of the model, the open-loop Simscape validation, the stability analysis and the original design of the three balance controllers were submitted with Milestones 1–2 and are only summarised in Section 3.

The notation matches Figure 1 of the project description.

| Symbol | Meaning | Unit |
|---|---|---|
| $\theta_0$ | arm angle, positive counter-clockwise seen from above | rad |
| $\theta_1$ | pendulum angle, $\theta_1 = 0$ **upright**, $\pi$ hanging | rad |
| $\tau$ | motor torque on the arm (the controller output, also written $u$) | N·m |
| $L_0$, $l_1$ | arm length to the pendulum, pivot to pendulum centre of mass | m |
| $m_1$, $J_0$, $J_1$ | pendulum mass, arm inertia, pendulum inertia | kg, kg·m² |
| $\mathbf{x}$ | state $[\theta_0,\ \dot\theta_0,\ \theta_1,\ \dot\theta_1]^T$ | – |
| $K$ | state-feedback gain, $\tau = -K\mathbf{x}$ | – |
| $E$ | pendulum energy, 0 at rest upright | J |
| mode | supervisor state: 0 IDLE, 1 SWING_UP, 2 BALANCE, 3 SAFE | – |

Short names: $I_0$ (all inertia about the motor axis, motor rotor included), $J_p = J_1 + m_1l_1^2$, $h = m_1L_0l_1 + I_{yz}$ (arm–pendulum coupling).

---

## 3. Starting point from Milestones 1–2

**Model.** Euler–Lagrange equations of the arm and the (bent) pendulum, validated against an independent Simscape Multibody model built from our CAD (agreement within $10^{-5}$ rad). In matrix form:

$$
\begin{bmatrix} I_0 + J_a\sin^2\theta_1 & h\cos\theta_1\\ h\cos\theta_1 & J_p\end{bmatrix}
\begin{bmatrix}\ddot\theta_0\\ \ddot\theta_1\end{bmatrix} =
\begin{bmatrix}\tau + h\sin\theta_1\,\dot\theta_1^2 - 2J_a\sin\theta_1\cos\theta_1\,\dot\theta_0\dot\theta_1\\ J_a\sin\theta_1\cos\theta_1\,\dot\theta_0^2 + m_1gl_1\sin\theta_1 - b_1\dot\theta_1\end{bmatrix}.
$$

**Linear model about upright** (with the rig-identified motor of Section 4, $\tau = \tau_{cmd} - b_m\dot\theta_0$):

$$
A = \begin{bmatrix} 0 & 1 & 0 & 0\\ 0 & -11.58 & -1.489 & 0.011\\ 0 & 0 & 0 & 1\\ 0 & 11.39 & 134.10 & -0.946\end{bmatrix},\quad
B = \begin{bmatrix}0\\ 146.3\\ 0\\ -143.9\end{bmatrix}.
$$

These numbers are for the fitted 250 rpm motor (Section 4). Eigenvalues 0, −12.74, −10.88, **+11.09** (upright is unstable, time constant 90 ms). The system is controllable and observable (rank 4).

**Balance controllers carried into Milestone 3.** The design procedure is the one of Milestone 2 (Figure 2): the same pole specifications for PID and PP and the same Bryson weights for the LQR. The LQR was retuned on the rig in Milestone 3 (Section 8), and all gains were recomputed for the 250 rpm motor:

| Controller | Law | Gains | Closed-loop poles |
|---|---|---|---|
| Cascade PID | $\theta_{1,ref} = K_a\theta_0 + K_b\dot\theta_0$, PID on $e = \theta_1 - \theta_{1,ref}$ | $K_p$ 6.336, $K_i$ 32.84, $K_d$ 0.302, $K_a$ −0.0499, $K_b$ −0.0196 | −10 ± 10j, −12.7, −2.5 ± 2.5j |
| Pole placement | $\tau = -K\mathbf x$ | $[-0.492\ \ -0.253\ \ -5.200\ \ -0.432]$ | −5 ± 5j, −15, −12.7 |
| LQR | $\tau = -K\mathbf x$ | $[-0.527\ \ -0.313\ \ -7.120\ \ -0.604]$ | −34.6, −10.0, −4.54 ± 2.98j |

The PID and PP gains are 3.6× smaller than with the 130 rpm motor (e.g. $K_p$ 22.86 → 6.34) because one N·m now accelerates the arm 3.7× more ($B_2$ = 146 instead of 39.9).

---

## 4. The rig and its safety features

| Part | What it is |
|---|---|
| Base | MDF box; the motor stands vertical in a 3D-printed bracket |
| Arm | 3D-printed encoder holder on the motor shaft (brass coupler) |
| Pendulum | 5 mm steel Allen key (legs 118.15 × 33.4 mm) in an aluminium coupler on the encoder shaft |
| Motor | GA25-370, 12 V, **250 rpm**, gear ratio 34:1, with its own encoder for $\theta_0$ (1496 counts/rev, 0.24°). Until 2026-12-18 the 130 rpm version (≈ 65:1, 2877 counts/rev) |
| Pendulum encoder | 600 ppr optical, ×4 quadrature = **2400 counts/rev** (0.15°), above the required 360 ppr |
| Electronics | ESP32-WROOM (Simulink hardware target), L298N motor driver, 12 V supply |
| Safety | **hardware e-stop** that cuts the 12 V supply; the e-stop contact is also read on pin D13 (a broken wire reads as e-stop); **soft limit** $|\theta_0| > 180°$ → SAFE (motor off) |

Wiring (pins, encoder and motor directions) is documented in `WIRING.md`.

**Identified on the rig during Milestone 3.** The simulation used to design the swing-up must reproduce the real arm, so these values were measured on the first (130 rpm) motor:

| Parameter | 130 rpm motor (measured) | Method |
|---|---|---|
| $K_e = K_t$ | 1.39 V·s/rad | steady arm speed at several voltages (`tools/motor_id`, `motor_id_fit.m`) |
| $b_m = K_tK_e/R$ | 0.293 N·m·s/rad | computed, $R$ = 6.6 Ω (multimeter) |
| $J_m$ (through the gearbox) | 2.5 × 10⁻² kg·m² | least-squares fit of a rig swing-up, $\ddot\theta_0 = 39.4\,u - 9.4\,\dot\theta_0$ ($R^2 = 0.84$) |
| $\tau_{max}$ | 2.0 N·m | 80 % of the 2.5 N·m stall torque |
| pendulum bearing | Coulomb 2.5 × 10⁻⁴ N·m | free-swing decay from 85°: the amplitude drops linearly (Coulomb, not viscous) |
| start voltage | 2.9–3.6 V still, 0.7 V moving | voltage ramp on the rig |
| back-EMF braking in fast moves | 0.65 $K_e$ | fitted on a recorded swing-up |

**Motor change (2026-12-18).** On 2026-12-18 every controller, including the unchanged PID, balanced worse than on 2026-12-13 and saturated the torque more often, and the arm had play that could not be tightened out. The arm encoder sits on the motor shaft, before the gearbox, so it cannot see gearbox play: the controller then acts on an arm angle that is not the real one. The motor was replaced by the **250 rpm** version of the same GA25-370 (same rotor and winding, gear ratio $N$ = 34 instead of 65.4). Its values follow from the measured ones by the gear ratio $r = 34/65.4 = 0.52$ ($K_e, K_t \propto N$, $J_m \propto N^2$); the start voltage was measured again (`tools/rig_test`):

| Parameter | 250 rpm motor (used now) |
|---|---|
| $K_e = K_t$ | 0.723 V·s/rad |
| $b_m = K_tK_e/R$ | 0.079 N·m·s/rad |
| $J_m$ (through the gearbox) | 6.8 × 10⁻³ kg·m² ($I_0$ = 6.9 × 10⁻³, was 25.1 × 10⁻³) |
| stall torque / $\tau_{max}$ | 1.31 N·m / **1.04 N·m** (80 %) |
| no-load arm speed | 16.6 rad/s (was ≈ 8) |
| start voltage | 3.6 V (+) / 1.7 V (−) still |

The motor rotor through the gearbox is still about 46× the inertia of the printed arm, the encoder and the pendulum together (170× with the 130 rpm motor). It dominates the arm dynamics, so every Milestone 3 design uses the model **with** the motor. In `params.m` one line, `p.motor.rpm = 250` (or 130), selects the motor; all gains are recomputed from it.

---

## 5. Milestone 3 requirements and design procedure

The swing-up and the supervisor follow the **standard control-system design procedure of the project description, Figure 2** [1]:

> **Physical system** (§4) → **Setting control requirements** (this section) → **Control system modelling** (§3, §4, §9) → **Apply control theory** (§6–§8) → **Verify control results** in simulation (§9) → **Test the control loop** on the rig (§11).

| # | Requirement | How it is met |
|---|---|---|
| H1 | Swing up from hanging at rest without help | kick + energy pumping (§6) |
| H2 | Hand over to balance only where the linear controller can hold the pendulum | capture region on $\theta_1$ **and** $\dot\theta_1$ (§7) |
| H3 | Recover from a fall automatically | release at $|\theta_1| > 45°$ → SWING_UP (§7) |
| H4 | Stop safely on an e-stop or if the arm runs too far | SAFE state checked first + hardware e-stop (§7) |
| H5 | The controller that was simulated is the one that runs on the hardware | one shared library block (§7.1) |
| R1–R5 | Balance: settling < 1.3 s, ζ ≥ 0.7, phase margin ≥ 45°, $|\tau| \le \tau_{max}$ (1.04 N·m), arm within ±35° | all three controllers (§8) |

---

## 6. Swing-up controller

**Energy-based swing-up** (Åström–Furuta [3]). The pendulum energy is 0 at rest upright and $-2m_1gl_1$ at rest hanging:

$$
E = \tfrac12 J_p\dot\theta_1^2 + m_1gl_1(\cos\theta_1 - 1).
$$

From the equations of motion, $\dot E \approx -h\cos\theta_1\,\dot\theta_1\,\ddot\theta_0$. Accelerating the arm with $\tau \propto (E - E_{ref})\,\dot\theta_1\cos\theta_1$ therefore makes $E$ approach $E_{ref}$ on every swing. The law used in the PUMP state is

$$
\tau = \operatorname{sat}_{\pm0.41}\!\big(k_E(E - E_{ref})\,\dot\theta_1\cos\theta_1 - k_{p0}\theta_0 - k_d\dot\theta_0\big) + \tfrac12 b_m\dot\theta_0 .
$$

The settings were first tuned on the 130 rpm motor (values in brackets) and then re-tuned in simulation for the 250 rpm motor:

| Setting | 250 rpm (130 rpm) | Reason |
|---|---|---|
| $k_E$ | 40 (30) | pumping gain |
| $E_{ref}$ | $0.10\,m_1gl_1$ ($0.03\,m_1gl_1$) | slightly above upright, so the pendulum arrives slowly and friction cannot stop it just short. With the lighter arm 0.03 left the swing stuck 21–26° below upright; 0.30 made it spin over the top at 8–9 rad/s on the rig |
| $k_{p0}$, $k_d$ | 0.083, 0.0083 (0.3, 0.03) | pull the arm back towards 0 and damp it while swinging; scaled with the arm inertia $I_0$ (× 0.28) |
| saturation | ±0.41 N·m (±1.5) | pump limit, below $\tau_{max}$; scaled with $I_0$ so the arm moves as before |
| $\tfrac12 b_m\dot\theta_0$ | half back-EMF compensation | full compensation was positive feedback on the arm speed (the real braking is weaker) and the arm ran away on the rig |
| KICK | 0.26 N·m for 0.2 s (0.5 N·m) | a pendulum hanging at rest has no swing to pump. The kick must beat the motor's start voltage, which does not scale with the gear ratio, so it keeps the old kick **voltage**: a kick scaled with the inertia (0.14 N·m) did not move the new motor on the rig |

---

## 7. Hybrid control architecture (Stateflow)

### 7.1 One controller block for simulation and hardware

`Furuta_Controller_Lib.slx` contains one library block, *Furuta controller*. Both the simulation (`Furuta_M3_Sim.slx`) and the ESP32 model (`Furuta_M3_HIL.slx`) use it, so the controller that was simulated is exactly the one that runs on the hardware. It runs every **2 ms (500 Hz)**:

1. **State estimate.** The encoders give angles only. Each speed is the angle difference over one sample, low-pass filtered at 25 Hz. $\theta_1$ is wrapped to $[-\pi, \pi)$.
2. **Supervisor (Stateflow).** Picks the mode and computes the swing-up torque inside the chart.
3. **Balance controllers.** PID / PP / LQR in an *enabled subsystem* that runs only in BALANCE, so the PID integral restarts at every catch. They act on the error from the arm angle held at the catch, which then decays to 0 (time constant 2 s).
4. **Torque selection and limit.** $\tau_{cmd} - b_m\dot\theta_0$ is kept within ±$\tau_{max}$ = ±1.04 N·m.

### 7.2 States, guards and transitions

```
IDLE ──[start && ~estop]──► RUN ┌ SWING_UP ┌ KICK ──after(0.2 s)──► PUMP ┐
  ▲ ◄────────[~start]─────────  │          └─────────────────────────────┘
  │                             │     │ [|θ1| < 20° && |θ1'| < 4 rad/s]   ▲ [|θ1| > 45°]
  │                             │     ▼                                   │
  │                             └ BALANCE ────────────────────────────────┘
  │                              │ [estop || |θ0| > 180°]   (checked first)
  └──[~estop && ~start]── SAFE ◄─┘                          IDLE ──[estop]──► SAFE
```

| State | mode | Control law executed |
|---|---|---|
| IDLE | 0 | τ = 0, waiting for START |
| SWING_UP / KICK | 1 | τ = 0.26 N·m for 0.2 s |
| SWING_UP / PUMP | 1 | energy-pumping law of §6 (computed inside the chart) |
| BALANCE | 2 | the selected stabilising controller: PID, PP or LQR (§3, §8) |
| SAFE | 3 | τ = 0, motor off, until the e-stop is released and STOP is pressed |

- **Capture region (guard into BALANCE):** $|\theta_1| < 20°$ **and** $|\dot\theta_1| < 4$ rad/s. The rate condition matters: on the rig (130 rpm motor), a pendulum arriving at ~6 rad/s drove the arm to the motor's top speed (~8 rad/s) while catching, and it was lost.
- **Release (fall-back to SWING_UP):** $|\theta_1| > 45°$. The pendulum is swung up and caught again.
- **Safety transitions (checked first):** an e-stop, or the arm beyond ±180° (the pendulum-encoder cable rides on the arm), leads to **SAFE**. The e-stop button also cuts the 12 V in hardware, so the motor stops even if the software hangs.

This is a hybrid system in the MCT411 sense: discrete modes with guards on continuous states, and a different continuous control law inside each mode.

---

## 8. Balance controllers retuned on the hardware

On the rig (130 rpm motor) the original LQR ($R = 1/\tau_{max}^2$, arm 20°, $K = [-5.73\ -2.16\ -43.3\ -3.67]$) vibrated the most of the three controllers. The vibration ranks with the $\dot\theta_1$ gain, because the speed is a noisy encoder difference (one count ≈ 1.3 rad/s at 500 Hz).

**LQR retuning (Bryson's rule [4], then torque made 8× more expensive):**

| Variable | Largest acceptable | Weight |
|---|---|---|
| $\theta_0$ | 40° (was 20°) | $Q_{11} = 2.05$ |
| $\dot\theta_0$ | not penalised | $Q_{22} = 0$ |
| $\theta_1$ | 10° | $Q_{33} = 32.8$ |
| $\dot\theta_1$ | 100°/s | $Q_{44} = 0.328$ |
| $\tau$ | $\tau_{max}$, × 8 | $R = 8/\tau_{max}^2$ (2.0 for 2.0 N·m; **7.40** for the 250 rpm motor's 1.04 N·m) |

On the 130 rpm motor this lowered the $\dot\theta_1$ gain from 3.67 to 1.64; in the rig-matched simulation the torque chatter dropped by 34 %, with the catch and the push recovery unchanged. The cost was a slower settling (1.26 s), so R1 was relaxed from 1.0 s to 1.3 s. The same weights give $K = [-0.527\ -0.313\ -7.12\ -0.604]$ for the 250 rpm motor.

**Re-check of all three controllers for the 250 rpm motor (`M2_control.m`):**

| Controller | Gain may drop by | Phase margin | Delay margin | Settling (10° start) | Stable plants (of 36) | R1–R5 |
|---|---|---|---|---|---|---|
| Cascade PID | 7.0 dB | **52.0°** | 37.6 ms | 0.96 s | 36 | met |
| Pole placement | 6.5 dB | **58.3°** | 45.6 ms | 0.96 s | 36 | met |
| LQR | 9.1 dB | **75.9°** | 34.4 ms | 1.14 s | 36 | met |

The loop is broken at the motor input. The smallest delay margin (34 ms) is 17× the 2 ms sample time. The 36 plants vary $m_1$ and $l_1$ by ±20 % and $J_m$ from 0.4× to 1.3×.

![Loop margins](figures/M2_margins.png)

---

## 9. Simulation of the hybrid system

`Furuta_M3_Sim.slx` = the shared controller block + encoder quantisation (whole counts, 2 ms) + the ESP32's actuator chain (dead zone, start voltage) + the motor + the CAD Simscape plant + a push input on the pendulum. The rig-identified effects of Section 4 (start voltage, Coulomb bearing friction, 0.65 $K_e$ braking) are included so the swing-up behaves like the rig. Script: `M3_hybrid.m`.

**Test:** start hanging at rest, START at t = 0, push on the pendulum at 8 s (0.005 N·m for 50 ms).

| Metric | Cascade PID | Pole placement | LQR |
|---|---|---|---|
| Caught at | 1.75 s | 1.75 s | 1.75 s |
| Max arm angle | 87.7° | 90.1° | 91.6° |
| Push: peak θ1 | 9.0° | 9.4° | **8.2°** |
| Push: recovery (back within ±2°) | 3.57 s | > 4 s ¹ | **0.76 s** |
| Push: peak torque / effort | 0.92 N·m / 0.33 N·m·s | 1.03 N·m / 0.39 N·m·s | 1.18 N·m / 0.42 N·m·s |
| Balancing at the end | yes | yes | yes |

¹ θ1 is back near 0 within 0.5 s, but a slow 2–3° sway with the arm lasts until the end of the 12 s run.

With the 250 rpm motor all three controllers stay below $\tau_{max}$ while balancing (0 % of the time at the limit) and the swing-up needs only 0.26–0.41 N·m.

![Swing-up, catch, balance and push in simulation](figures/M3_swingup_push.png)

**Safety transitions**
- **E-stop** while balancing: SAFE at once, τ = 0 (`figures/M3_estop.png`).
- **Soft limit**, tested with the limit set to 30°: SAFE at 0.21 s, motor off.

**Largest push that can be rejected.** Sweeping the 50 ms push strength, PID and LQR survive 0.010 N·m and PP 0.008 N·m. With the 130 rpm motor every controller fell between 0.0065 and 0.0075 N·m, and more aggressive LQR variants or a 20 % higher torque limit moved this by at most one step. The limit is set by the actuator: the new motor has half the stall torque but a quarter of the reflected inertia, so the arm can accelerate about twice as fast ($B_2\tau_{max}$ = 152 rad/s² instead of 80 rad/s²) and has twice the top speed.

---

## 10. Hardware-in-the-loop implementation, dashboard and digital twin

### 10.1 `Furuta_M3_HIL.slx` on the ESP32

| Part | What it does |
|---|---|
| Encoders | our own ×4 quadrature decoder: an interrupt on every edge of A and B. Counts → rad; +π on the pendulum (the rig is switched on hanging) |
| Commands | serial packets from the dashboard (start, e-stop, controller choice) + the e-stop pin D13 |
| Controller | the shared library block of §7.1 (Stateflow supervisor + three balance controllers), 500 Hz |
| Actuator | $V = (R/K_t)\tau_{cmd}$ → motor off below 0.05 V → start-voltage compensation (3.3 V still / 0.7 V moving, faded in over the first 0.5 V) → PWM on the L298N |
| Telemetry | θ0, θ1, u and mode to the PC every 20 ms over USB |

The controller, including the Stateflow chart, runs **on the hardware in real time**. The PC only displays the data and sends the operator commands.

### 10.2 Dashboard and digital twin (`furuta_dashboard.m`)

One window shows:
- a **3D digital twin** built from our CAD meshes, moved by the **measured θ0 and θ1** from the ESP32 (the same signals the controller uses), so it moves together with the real pendulum;
- live plots of **θ1, θ0 and the control signal u**;
- the **active hybrid state** as a coloured lamp (IDLE / SWING_UP / BALANCE / SAFE);
- the buttons START, STOP, E-STOP and RECORD, and the controller menu (PID / PP / LQR).

The same dashboard can run the simulation instead of the rig (Source = Simulation), which is how the twin was tested before the hardware existed.

---

## 11. Experimental results and simulation vs experiment

### 11.1 Swing-up and balance on the rig

All three controllers swing the pendulum up from hanging and balance it until STOP (250 rpm motor, 2026-12-18). Balance numbers are taken from 1 s after the catch, before any push.

| Controller (recording) | Caught after START | Balanced | θ1 rms / max | Arm range | u rms | Time at torque limit |
|---|---|---|---|---|---|---|
| Cascade PID (14:41) | 1.21 s | 13 s ² | 1.08° / 3.8° | −16 … +28° | 0.16 N·m | 0 % |
| Pole placement (14:44) | 2.01 s | **31 s, until STOP** | **0.85° / 4.2°** | −22 … +43° | 0.23 N·m | 0.1 % |
| LQR (14:49) | 1.60 s | **34 s, until STOP** (3 taps near the end) | 2.29° / 11.1° | −36 … +63° | 0.72 N·m | 5.9 % |

² The pendulum fell when the motor did not respond to a full-torque command for 0.3 s (§12); a later START in the same recording caught it again and balanced until STOP.

**Old vs new motor.** With the 130 rpm motor on 2026-12-18 the same designs gave θ1 rms 4.0° (PP) and 4.7° (LQR) with the torque at its limit 13–18 % of the time. With the 250 rpm motor: 0.85° and 2.3°, at the limit 0–6 % of the time. The best balance on the old motor was the PID on 2026-12-13 (1.6°). This confirms that the gearbox play, not the controllers, caused the shaking.

### 11.2 Overlaid simulation vs experiment

The same test (same controller, start from hanging at rest, START at t = 0) was run in `Furuta_M3_Sim` and on the rig (`tools/report_sim_vs_rig.m`).

![Rig vs simulation: swing-up, catch and balance](figures/report_sim_vs_rig.png)

| Metric | PID rig / sim | PP rig / sim | LQR rig / sim |
|---|---|---|---|
| Catch time | 1.21 / 1.75 s | 2.01 / 1.75 s | 1.60 / 1.75 s |
| Arm swing before the catch | 64° / 79° | 80° / 79° | 73° / 79° |
| θ1 rms while balancing (to 12 s) | 0.93° / 1.36° | 1.19° / 1.54° | 2.33° / 1.25° |
| u rms while balancing | 0.16 / 0.08 N·m | 0.37 / 0.10 N·m | 0.73 / 0.11 N·m |
| Torque step per 20 ms (rms) | 0.10 / 0.10 N·m | 0.23 / 0.12 N·m | 0.45 / 0.14 N·m |

**Push on the PID, rig vs simulation**

![PID push, rig vs simulation](figures/report_push_pid.png)

| | Rig (hand tap, 14:41 run) | Simulation (0.010 N·m for 50 ms) |
|---|---|---|
| Peak θ1 | 23.8° | 23.2° |
| Back near upright | ≈ 0.55 s after the 12° crossing (then within ±3°) | 0.45 s (within ±2°) |
| Peak torque | 1.53 N·m commanded (limited to 1.04) | 1.73 N·m commanded |

0.010 N·m is also the largest 50 ms push the simulated PID survives (§9), so this tap was close to the limit.

### 11.3 Analysis of the differences

1. **The swing-up and the catch match well.** The rig caught the pendulum 1.2–2.0 s after START against 1.75 s in the simulation; the difference is about one half-swing, depending on when the swing first enters the capture region. The arm swing before the catch agrees within 15°. The energy pumping is therefore modelled correctly even after the motor change, which depended on the rig identification of Section 4 (Coulomb bearing friction, start voltage, back-EMF braking) and on scaling the motor values with the gear ratio.
2. **The PID and PP balance match closely.** The rig θ1 rms (0.93°, 1.19°) is even slightly below the simulation's (1.36°, 1.54°), and the PID torque steps are equal (0.10 N·m). The rig's torque is 2–4× larger in rms: the simulated sensor noise is only the encoder quantisation, while the rig adds mechanical vibration.
3. **The LQR wobbles about 2× more on the rig and its torque chatters 3× more.** It has the largest $\dot\theta_1$ gain of the three (0.604 against $K_d$ = 0.302 and 0.432 for PP), and two effects are only partly in the model:
   - *Speed noise.* The speeds are encoder differences. One pendulum count over one 2 ms sample is 1.3 rad/s (≈ 0.35 rad/s after the 25 Hz filter), and the $\dot\theta_1$ gain turns that noise into torque.
   - *Actuator non-linearity.* The L298N + motor needs 1.7–3.6 V to start. Near zero torque, each sign change of the command produces a voltage jump. The start-voltage ramp reduces this but does not remove it.
4. **The push response agrees in size and shape** (23.8° on the rig vs 23.2° in the model, Figure above). In both, the controller first drives the arm hard (1.5–1.7 N·m commanded, clipped to 1.04), the pendulum swings back with one overshoot of about 15° (rig) and 5° (model), and it is upright again after about 0.5 s. The rig's larger overshoot fits a slightly weaker real motor in fast moves and the play that is left in the coupling.
5. **The disturbance limit is the motor, not the controller** (§9). In the LQR run at 14:46 a hard push knocked the pendulum past the release angle; the arm ran past 180° and the soft limit switched to SAFE, exactly as designed.

### 11.4 Repeatability (rig, 250 rpm motor, 2026-12-18)

| Controller | Swing-ups | Caught after START | Pushes / taps survived | Ended |
|---|---|---|---|---|
| Cascade PID | 2 | 1.21 s, 1.7 s | 3 taps up to 24° | balancing at STOP |
| Pole placement | 1 | 2.01 s | – | balancing at STOP |
| LQR | 3 (one: motor did not start, §12) | 1.57 s, 1.60 s | 3 taps up to 19° | balancing at STOP (14:49); SAFE after a hard push (14:46) |

- Every swing-up in which the motor responded caught the pendulum, in 1.2–2.0 s; on the 130 rpm motor the catch took 1.3–2.3 s in every run of 2026-12-07, 13 and 18.
- After a fall the supervisor switched back to SWING_UP at once. Catching again after a fall was shown on the 130 rpm motor (2026-12-07: PID after 1.9 s, PP after 0.4 s, LQR after 0.5 s); on 2026-12-18 the only fall that was not a hard push came from the motor fault of §12, so the re-swing could not start.

---

## 12. Limitations and future work

1. **Speeds are estimated** from the encoder angles. A Kalman filter or observer would lower the speed noise, and with it the chatter of the LQR.
2. **The motor is the main limit.** Its stall torque (1.31 N·m) and the back-EMF bound the largest push that can be rejected. The 250 rpm motor values are scaled from the 130 rpm measurements by the gear ratio; a new identification run (`tools/motor_id`) would refine $K_e$ and $J_m$.
3. **Intermittent motor fault.** In 4 of the 10 recorded runs with the new motor, the arm did not move for a while although the controller commanded up to the full 12 V (the arm encoder stayed constant). Each time the arm was near its home position (θ0 between −4° and 0°). Ordinary stiction would break at full voltage, so a tight spot in the new motor's gearbox or coupling at that angle, or a loose motor wire, is the likely cause; it is still being checked.
4. **After a fall, the swing-up starts from wherever the arm is.** If the arm is already far off centre it can reach the 180° soft limit (→ SAFE). Stronger arm centring at large $\theta_0$ would fix this.
5. **Hand pushes are not repeatable in strength.** A small spring-loaded striker would standardise the disturbance test.

---

## 13. Conclusion

- The Milestone 2 balance controllers were combined with an energy-based swing-up in a Stateflow supervisor with a capture region on $\theta_1$ and $\dot\theta_1$, automatic re-swing after a fall, and safety transitions to SAFE.
- One controller library block runs both in simulation and on the ESP32 at 500 Hz, so what was simulated is what runs on the hardware.
- The first 130 rpm motor had gearbox play that made every controller shake; with the 250 rpm version of the same motor, and the gains and swing-up re-derived for it from the same design procedure, all three controllers swing the real pendulum up in 1.2–2.0 s and balance it (best: pole placement, θ1 rms 0.85°, 31 s until STOP). All three meet every requirement, with phase margins of 52–76°.
- A live dashboard with a 3D digital twin, driven by the measured encoder angles, shows the rig and the active state and gives START / STOP / E-STOP.
- Simulation and experiment agree on the swing-up and the catch. The remaining balance differences are explained by speed-estimation noise, the actuator dead zone and the LQR's larger speed gain, and the push limit is set by the motor. A 24° hand tap on the PID matched the simulation within 1°.

---

## 14. References

[1] MCT411 / MCT413s / MCT414, *Furuta Pendulum – Major Task Project Description*, Mechatronics Engineering Department, Faculty of Engineering, Ain Shams University, Fall 2026 (Figure 1: notation; Figure 2: standard control design procedure; §4.7: metrics).
[2] Our Milestones 1–2 submission, 20 November 2026: model derivation, Simscape validation, stability analysis and design of the three balance controllers.
[3] K. J. Åström and K. Furuta, "Swinging up a pendulum by energy control," *Automatica*, vol. 36, no. 2, pp. 287–295, 2000.
[4] A. E. Bryson and Y.-C. Ho, *Applied Optimal Control*, Hemisphere, 1975 (Bryson's rule for Q and R).
[5] G. F. Franklin, J. D. Powell and A. Emami-Naeini, *Feedback Control of Dynamic Systems*, 8th ed., Pearson, 2019 (stability margins, LQR).
[6] B. S. Cazzolato and Z. Prime, "On the Dynamics of the Furuta Pendulum," *Journal of Control Science and Engineering*, vol. 2011, Article ID 528341, 2011.
[7] The MathWorks, *Simulink, Stateflow, Simscape Multibody, Control System Toolbox, Simulink Coder and Simulink Support Package for Arduino Hardware (ESP32)* documentation.
[8] Reference videos listed in §9 of the project description [1], consulted for mechanical layout ideas only.

---

### Appendix A – Milestone 3 files

| File | Purpose |
|---|---|
| `params.m`, `controllers.m` | all parameters and all controller and supervisor settings |
| `M3_hybrid.m` | hybrid simulation: swing-up, catch, push, e-stop, soft limit |
| `Furuta_Controller_Lib.slx` | the shared controller block (Stateflow + PID/PP/LQR) |
| `Furuta_M3_Sim.slx` | rig-matched simulation of the hybrid system |
| `Furuta_M3_HIL.slx` | the ESP32 hardware-in-the-loop model |
| `furuta_dashboard.m`, `open_dashboard.bat` | dashboard + digital twin |
| `tools/report_sim_vs_rig.m` | the overlays and tables of §11.2 |
| `tools/motor_id`, `motor_id_fit.m` | motor identification on the rig |
| `tools/rig_test/` | hardware check sketch: encoders, motor test, start-voltage ramp |
| `recordings/` | rig recordings (θ0, θ1, u, mode at 20 ms) |
| `WIRING.md` | pins, encoder and motor directions |
