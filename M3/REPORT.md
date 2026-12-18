# Furuta Pendulum – Milestone 3: Hybrid Control, Hardware-in-the-Loop and Digital Twin

**Technical report – Milestone 3 (Phase 3, final submission)**
MCT411 / MCT413s / MCT414 Modern Control – Fall 2026 · Mechatronics Engineering Department, Faculty of Engineering, Ain Shams University

Team: **[team number / name]** · Section: **[section]** · Date: 18 December 2026

---

## Abstract

Milestones 1 and 2 (submitted 20 November 2026) gave the nonlinear and linear Furuta model and three balance controllers: cascade PID, pole placement and LQR. This report covers **Milestone 3**: turning those controllers into a complete hybrid system that runs on the real pendulum.

- **Rig identification.** The motor, bearing friction and driver dead zone were measured on our own rig. The models used in this milestone include them.
- **Swing-up.** An energy-based controller swings the pendulum up from hanging at rest.
- **Hybrid supervisor.** A Stateflow chart (IDLE / SWING_UP / BALANCE / SAFE) catches the pendulum inside a capture region on $\theta_1$ and $\dot\theta_1$, hands over to the selected balance controller, swings up again after a fall, and goes to SAFE on an e-stop or the arm soft limit.
- **Hardware-in-the-loop.** The same Simulink controller block, chart included, runs on an ESP32 at 500 Hz. All three controllers swing the real pendulum up (catch 1.4–1.8 s after START) and balance it.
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
| 2026-12-18 | LQR retuned (R × 8, arm 40°); push tests; simulation vs rig comparison; this report | [#] |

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
A = \begin{bmatrix} 0 & 1 & 0 & 0\\ 0 & -11.68 & -0.406 & 0.003\\ 0 & 0 & 0 & 1\\ 0 & 11.48 & 133.04 & -0.938\end{bmatrix},\quad
B = \begin{bmatrix}0\\ 39.88\\ 0\\ -39.22\end{bmatrix}.
$$

Eigenvalues 0, −12.34, −11.34, **+11.07** (upright is unstable, time constant 90 ms). The system is controllable and observable (rank 4).

**Balance controllers carried into Milestone 3** (designed by the Figure 2 procedure in Milestone 2; the LQR was retuned on the rig in Milestone 3, Section 8):

| Controller | Law | Gains | Closed-loop poles |
|---|---|---|---|
| Cascade PID | $\theta_{1,ref} = K_a\theta_0 + K_b\dot\theta_0$, PID on $e = \theta_1 - \theta_{1,ref}$ | $K_p$ 22.86, $K_i$ 119.06, $K_d$ 1.081, $K_a$ −0.049, $K_b$ −0.0194 | −10 ± 10j, −12.3, −2.5 ± 2.5j |
| Pole placement | $\tau = -K\mathbf x$ | $[-1.749\ \ -0.913\ \ -18.73\ \ -1.559]$ | −5 ± 5j, −15, −12.3 |
| LQR | $\tau = -K\mathbf x$ | $[-1.013\ \ -0.865\ \ -19.46\ \ -1.637]$ | −22.5, −9.96, −5.57, −4.29 |

---

## 4. The rig and its safety features

| Part | What it is |
|---|---|
| Base | MDF box; the motor stands vertical in a 3D-printed bracket |
| Arm | 3D-printed encoder holder on the motor shaft (brass coupler) |
| Pendulum | 5 mm steel Allen key (legs 118.15 × 33.4 mm) in an aluminium coupler on the encoder shaft |
| Motor | GA25-370, 12 V, 130 rpm, gear ratio ≈ 65:1, with its own encoder for $\theta_0$ (2877 counts/rev, 0.125°) |
| Pendulum encoder | 600 ppr optical, ×4 quadrature = **2400 counts/rev** (0.15°), above the required 360 ppr |
| Electronics | ESP32-WROOM (Simulink hardware target), L298N motor driver, 12 V supply |
| Safety | **hardware e-stop** that cuts the 12 V supply; the e-stop contact is also read on pin D13 (a broken wire reads as e-stop); **soft limit** $|\theta_0| > 180°$ → SAFE (motor off) |

Wiring (pins, encoder and motor directions) is documented in `WIRING.md`.

**Identified on the rig during Milestone 3.** The simulation used to design the swing-up must reproduce the real arm, so these values were measured:

| Parameter | Value | Method |
|---|---|---|
| $K_e = K_t$ | 1.39 V·s/rad | steady arm speed at several voltages (`tools/motor_id`, `motor_id_fit.m`) |
| $b_m = K_tK_e/R$ | 0.293 N·m·s/rad | computed, $R$ = 6.6 Ω (multimeter) |
| $J_m$ (through the gearbox) | 2.5 × 10⁻² kg·m² | least-squares fit of a rig swing-up, $\ddot\theta_0 = 39.4\,u - 9.4\,\dot\theta_0$ ($R^2 = 0.84$) |
| $\tau_{max}$ | 2.0 N·m | 80 % of the 2.5 N·m stall torque |
| pendulum bearing | Coulomb 2.5 × 10⁻⁴ N·m | free-swing decay from 85°: the amplitude drops linearly (Coulomb, not viscous) |
| start voltage | 2.9–3.6 V still, 0.7 V moving | voltage ramp on the rig |
| back-EMF braking in fast moves | 0.65 $K_e$ | fitted on a recorded swing-up |

The motor rotor through the 65:1 gearbox is about 170× the inertia of the printed arm, the encoder and the pendulum together. It dominates the arm dynamics, so every Milestone 3 design uses the model **with** the motor.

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
| R1–R5 | Balance: settling < 1.3 s, ζ ≥ 0.7, phase margin ≥ 45°, $|\tau| \le 2$ N·m, arm within ±35° | all three controllers (§8) |

---

## 6. Swing-up controller

**Energy-based swing-up** (Åström–Furuta [3]). The pendulum energy is 0 at rest upright and $-2m_1gl_1$ at rest hanging:

$$
E = \tfrac12 J_p\dot\theta_1^2 + m_1gl_1(\cos\theta_1 - 1).
$$

From the equations of motion, $\dot E \approx -h\cos\theta_1\,\dot\theta_1\,\ddot\theta_0$. Accelerating the arm with $\tau \propto (E - E_{ref})\,\dot\theta_1\cos\theta_1$ therefore makes $E$ approach $E_{ref}$ on every swing. The law used in the PUMP state is

$$
\tau = \operatorname{sat}_{\pm1.5}\!\big(k_E(E - E_{ref})\,\dot\theta_1\cos\theta_1 - k_{p0}\theta_0 - k_d\dot\theta_0\big) + \tfrac12 b_m\dot\theta_0 .
$$

| Setting | Value | Reason |
|---|---|---|
| $k_E$ | 30 | pumping gain (the heavy arm needs a strong push) |
| $E_{ref}$ | $0.03\,m_1gl_1$ | slightly above upright, so the pendulum arrives slowly (≈ 2.8 rad/s) and friction cannot stop it just short. 0.30 made it spin over the top at 8–9 rad/s on the rig |
| $k_{p0}$, $k_d$ | 0.3, 0.03 | pull the arm back towards 0 and damp it while swinging |
| saturation | ±1.5 N·m | pump limit, below $\tau_{max}$ |
| $\tfrac12 b_m\dot\theta_0$ | half back-EMF compensation | full compensation was positive feedback on the arm speed (the real braking is weaker) and the arm ran away on the rig |
| KICK | 0.5 N·m for 0.2 s | a pendulum hanging at rest has no swing to pump |

---

## 7. Hybrid control architecture (Stateflow)

### 7.1 One controller block for simulation and hardware

`Furuta_Controller_Lib.slx` contains one library block, *Furuta controller*. Both the simulation (`Furuta_M3_Sim.slx`) and the ESP32 model (`Furuta_M3_HIL.slx`) use it, so the controller that was simulated is exactly the one that runs on the hardware. It runs every **2 ms (500 Hz)**:

1. **State estimate.** The encoders give angles only. Each speed is the angle difference over one sample, low-pass filtered at 25 Hz. $\theta_1$ is wrapped to $[-\pi, \pi)$.
2. **Supervisor (Stateflow).** Picks the mode and computes the swing-up torque inside the chart.
3. **Balance controllers.** PID / PP / LQR in an *enabled subsystem* that runs only in BALANCE, so the PID integral restarts at every catch. They act on the error from the arm angle held at the catch, which then decays to 0 (time constant 2 s).
4. **Torque selection and limit.** $\tau_{cmd} - b_m\dot\theta_0$ is kept within ±2.0 N·m.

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
| SWING_UP / KICK | 1 | τ = 0.5 N·m for 0.2 s |
| SWING_UP / PUMP | 1 | energy-pumping law of §6 (computed inside the chart) |
| BALANCE | 2 | the selected stabilising controller: PID, PP or LQR (§3, §8) |
| SAFE | 3 | τ = 0, motor off, until the e-stop is released and STOP is pressed |

- **Capture region (guard into BALANCE):** $|\theta_1| < 20°$ **and** $|\dot\theta_1| < 4$ rad/s. The rate condition matters: on the rig, a pendulum arriving at ~6 rad/s drove the arm to the motor's top speed (~8 rad/s) while catching, and it was lost.
- **Release (fall-back to SWING_UP):** $|\theta_1| > 45°$. The pendulum is swung up and caught again.
- **Safety transitions (checked first):** an e-stop, or the arm beyond ±180° (the pendulum-encoder cable rides on the arm), leads to **SAFE**. The e-stop button also cuts the 12 V in hardware, so the motor stops even if the software hangs.

This is a hybrid system in the MCT411 sense: discrete modes with guards on continuous states, and a different continuous control law inside each mode.

---

## 8. Balance controllers retuned on the hardware

On the rig the original LQR ($R = 1/\tau_{max}^2$, arm 20°, $K = [-5.73\ -2.16\ -43.3\ -3.67]$) vibrated the most of the three controllers. The vibration ranks with the $\dot\theta_1$ gain, because the speed is a noisy encoder difference (one count ≈ 1.3 rad/s at 500 Hz).

**LQR retuning (Bryson's rule [4], then torque made 8× more expensive):**

| Variable | Largest acceptable | Weight |
|---|---|---|
| $\theta_0$ | 40° (was 20°) | $Q_{11} = 2.05$ |
| $\dot\theta_0$ | not penalised | $Q_{22} = 0$ |
| $\theta_1$ | 10° | $Q_{33} = 32.8$ |
| $\dot\theta_1$ | 100°/s | $Q_{44} = 0.328$ |
| $\tau$ | $\tau_{max}$ = 2.0 N·m, × 8 | $R = 8/\tau_{max}^2 = 2.0$ |

This lowers the $\dot\theta_1$ gain from 3.67 to 1.64. In the rig-matched simulation the torque chatter dropped by 34 %, with the catch and the push recovery unchanged. The cost is a slower settling (1.26 s), so R1 was relaxed from 1.0 s to 1.3 s.

**Re-check of all three controllers after the change (`M2_control.m`):**

| Controller | Gain may drop by | Phase margin | Delay margin | Stable plants (of 36) | R1–R5 |
|---|---|---|---|---|---|
| Cascade PID | 6.9 dB | **51.4°** | 37.9 ms | 36 | met |
| Pole placement | 6.4 dB | **57.7°** | 46.2 ms | 36 | met |
| LQR | 7.5 dB | **67.7°** | 44.2 ms | 36 | met |

The loop is broken at the motor input. The smallest delay margin (38 ms) is 19× the 2 ms sample time. The 36 plants vary $m_1$ and $l_1$ by ±20 % and $J_m$ from 0.4× to 1.3×, which covers both rig estimates of $J_m$.

![Loop margins](figures/M2_margins.png)

---

## 9. Simulation of the hybrid system

`Furuta_M3_Sim.slx` = the shared controller block + encoder quantisation (whole counts, 2 ms) + the ESP32's actuator chain (dead zone, start voltage) + the motor + the CAD Simscape plant + a push input on the pendulum. The rig-identified effects of Section 4 (start voltage, Coulomb bearing friction, 0.65 $K_e$ braking) are included so the swing-up behaves like the rig. Script: `M3_hybrid.m`.

**Test:** start hanging at rest, START at t = 0, push on the pendulum at 8 s (0.005 N·m for 50 ms).

| Metric | Cascade PID | Pole placement | LQR |
|---|---|---|---|
| Caught at | 1.70 s | 1.70 s | 1.70 s |
| Max arm angle | 114.9° | 91.2° | 91.2° |
| Push: peak θ1 | 8.9° | 9.6° | **7.1°** |
| Push: recovery (back within ±2°) | 2.29 s | 3.84 s | **0.79 s** |
| Push: peak torque / effort | 2.95 N·m / 1.14 N·m·s | 3.01 N·m / 1.26 N·m·s | 2.97 N·m / 1.12 N·m·s |
| Balancing at the end | yes | yes | yes |

![Swing-up, catch, balance and push in simulation](figures/M3_swingup_push.png)

**Safety transitions**
- **E-stop** while balancing: SAFE at once, τ = 0 (`figures/M3_estop.png`).
- **Soft limit**, tested with the limit set to 30°: SAFE at 0.44 s, motor off.

**Largest push that can be rejected.** Sweeping the 50 ms push strength, every controller falls between 0.0065 and 0.0075 N·m. More aggressive LQR variants and a 20 % higher torque limit moved this by at most one step. The limit is set by the actuator: the pendulum is knocked at ~110°/s, catching it needs more than the 2.5 N·m stall torque, and the back-EMF removes torque as the arm speeds up.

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

All three controllers swing the pendulum up from hanging and balance it until STOP. Balance numbers are taken from 1 s after the catch.

| Controller (recording) | Caught after START | θ1 rms / max | Arm range | u rms | Time at torque limit |
|---|---|---|---|---|---|
| Cascade PID (2026-12-13) | 1.80 s | 1.6° / 4.8° | −5 … +44° | 0.54 N·m | 0.2 % |
| Pole placement (2026-12-18) | 1.72 s | 4.0° / 11.0° | −23 … +17° | 1.32 N·m | 12.6 % |
| LQR (2026-12-18) | 1.38 s | 4.7° / 12.3° | −26 … +33° | 1.49 N·m | 17.7 % |

The retuned LQR balanced for **27 s without a fall** (2026-12-18 10:54), with the arm within ±33°.

### 11.2 Overlaid simulation vs experiment

The same test (same controller, start from hanging at rest, START at t = 0) was run in `Furuta_M3_Sim` and on the rig (`tools/report_sim_vs_rig.m`).

![Rig vs simulation: swing-up, catch and balance](figures/report_sim_vs_rig.png)

| Metric | PID rig / sim | PP rig / sim | LQR rig / sim |
|---|---|---|---|
| Catch time | 1.80 / 1.70 s | 1.72 / 1.70 s | 1.38 / 1.70 s |
| Arm swing before the catch | 71° / 91° | 114° / 91° | 95° / 91° |
| θ1 rms while balancing | 1.6° / 1.5° | 4.0° / 1.6° | 4.7° / 1.2° |
| u rms while balancing | 0.54 / 0.26 N·m | 1.32 / 0.29 N·m | 1.49 / 0.28 N·m |
| Torque step per 20 ms (rms) | 0.32 / 0.29 N·m | 0.86 / 0.30 N·m | 0.97 / 0.32 N·m |

**Push on the LQR, rig vs simulation**

![LQR push, rig vs simulation](figures/report_push_lqr.png)

| | Rig (hand push) | Simulation (0.0028 N·m for 0.3 s) |
|---|---|---|
| Peak θ1 | 22.3° | 19.2° |
| Back within ±2° | 0.77 s after the 12° crossing | 1.40 s |
| Peak torque | ≈ 3.8 N·m commanded (limited to 2) | ≈ 3 N·m commanded |

### 11.3 Analysis of the differences

1. **The swing-up and the catch match well.** Catch times agree within 0.1 s for PID and PP. For the LQR the rig caught 0.3 s earlier: its swing entered the capture region one half-swing sooner. The arm swing before the catch is within ±25°. The energy pumping is therefore modelled correctly, which depended on the rig identification of Section 4 (Coulomb bearing friction, start voltage, measured back-EMF braking).
2. **The PID balance matches closely** (θ1 rms 1.6° vs 1.5°, torque steps 0.32 vs 0.29 N·m). The PID has the smallest speed gain ($K_d$ = 1.08) and passes the least encoder noise to the motor.
3. **PP and LQR wobble 2.5–4× more on the rig than in simulation**, and their torque chatters about 3× more. Three effects are only partly in the model:
   - *Speed noise.* The speeds are encoder differences. One count is ≈ 1.3 rad/s at 500 Hz, and the $\dot\theta_1$ gain (1.56 / 1.64 vs 1.08 for the PID) turns that noise into torque. The simulation quantises the encoders, but the rig adds mechanical vibration on top.
   - *Actuator non-linearity.* The L298N + motor needs ≈ 3 V to start and loses ≈ 1.5–2 V across the driver. Near zero torque, each sign change of the command produces a voltage jump. The start-voltage ramp reduced this but did not remove it.
   - *Rig condition.* The PP and LQR runs were recorded on 2026-12-18. That day the same firmware balanced worse than on 2026-12-13 for every controller (the PID's θ1 rms over the first 10 s of balance rose from 2.2° to 3.1°), which points to mechanical play in the arm hub or the gearbox. The PID overlay is from 2026-12-13.
4. **The push response agrees in shape.** On both the rig and the model the controller first saturates the torque, then the pendulum returns with one small overshoot. The rig survived a slightly larger lean (22° vs 19°) and recovered faster. A likely reason is that the model's motor is a little weaker than the real one in fast balance moves (the 0.65 $K_e$ braking was fitted on a swing-up), and the hand push is shorter and less uniform than the model's 0.3 s rectangle.
5. **The disturbance limit is the motor, not the controller** (§9). On the rig a second, harder push on 2026-12-18 asked for 4.4 N·m; the arm ran to 180° and the soft limit switched to SAFE, exactly as designed.

### 11.4 Repeatability (rig, 2026-12-07)

| Controller | First catch | Knocked over | Caught again | Balancing at end |
|---|---|---|---|---|
| Cascade PID | 1.88 s | once | after 1.9 s | yes |
| Pole placement | 1.34 s | twice | after 0.4 s; the second time the arm passed 180° → SAFE | no (motor off, as designed) |
| LQR | 2.30 s | once | after 0.5 s | yes |

- Taps that only leaned the pendulum (up to 17–22°) were absorbed by all three controllers.
- The swing-up caught the pendulum in 1.3–2.3 s in every run recorded on 2026-12-07, 13 and 18, so the catch is repeatable, and after a fall the supervisor swung the pendulum up and caught it again.

---

## 12. Limitations and future work

1. **Speeds are estimated** from the encoder angles. A Kalman filter or observer would lower the speed noise, and with it the chatter of PP and LQR.
2. **The motor is the main limit.** Its top speed (~8 rad/s) and stall torque (2.5 N·m) bound the catch speed and the largest push that can be rejected. A 250 rpm (34:1) version of the same motor, with half the reflected inertia and less gearbox play, is being fitted; the gains and the swing-up will be re-derived from `params.m` for it.
3. **After a fall, the swing-up starts from wherever the arm is.** If the arm is already far off centre it can reach the 180° soft limit (→ SAFE). Stronger arm centring at large $\theta_0$ would fix this.
4. **Hand pushes are not repeatable in strength.** A small spring-loaded striker would standardise the disturbance test.

---

## 13. Conclusion

- The Milestone 2 balance controllers were combined with an energy-based swing-up in a Stateflow supervisor with a capture region on $\theta_1$ and $\dot\theta_1$, automatic re-swing after a fall, and safety transitions to SAFE.
- One controller library block runs both in simulation and on the ESP32 at 500 Hz, so what was simulated is what runs on the hardware.
- All three controllers swing the real pendulum up in 1.4–1.8 s and balance it. The LQR was retuned on the rig against encoder-noise vibration and still meets every requirement with a 67.7° phase margin.
- A live dashboard with a 3D digital twin, driven by the measured encoder angles, shows the rig and the active state and gives START / STOP / E-STOP.
- Simulation and experiment agree on the swing-up and the catch. The remaining balance differences are explained by speed-estimation noise, the actuator dead zone and the rig's mechanical condition, and the push limit is set by the motor.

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
| `recordings/` | rig recordings (θ0, θ1, u, mode at 20 ms) |
| `WIRING.md` | pins, encoder and motor directions |
