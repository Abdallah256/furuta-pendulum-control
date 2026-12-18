# Change log – Furuta pendulum

Dated history of the MATLAB/Simulink work. Older versions are kept as separate folders (`V1`, `V1.5`, `V2`, `V3`) next to `V4`.

## 2026-12-18 – V5.5: 250 rpm motor
- Rig 2026-12-18 morning: every controller, the unchanged PID too, balanced worse than on 12-13 (torque at the limit 13–18 % of the time for PP/LQR). The arm had play that could not be tightened out: gearbox play, which the arm encoder (on the motor shaft, before the gearbox) cannot see.
- Motor replaced by the GA25-370 **250 rpm** (34:1). `params.m`: `p.motor.rpm = 250` (130 = old motor) scales N, Ke, Kt (× 0.52), Jm (× 0.52²) and tau_max (2.0 → 1.04 N·m) from the 130 rpm measurements. I0 0.0251 → 0.0069. Arm encoder 1496 counts/rev.
- Gains recomputed by the same design (`controllers.m`): PID Kp 6.34 Ki 32.8 Kd 0.302; PP K = [−0.492 −0.253 −5.20 −0.432]; LQR (R = 8/τmax² = 7.40) K = [−0.527 −0.313 −7.12 −0.604]. M2: R1–R5 met, 36/36 plants stable, PM 52 / 58 / 76°.
- Swing-up retuned (`controllers.m`, rpm 250 block): arm gains and pump limit × I0 ratio (0.28), kE 40, E_ref 0.10·m1·g·l1, pump ±0.41 N·m. Kick 0.26 N·m: a kick scaled with the inertia (0.14 N·m) did not move the new motor on the rig; it keeps the old kick voltage instead.
- Simulation: all three catch at 1.75 s; largest 50 ms push survived 0.010 N·m (PID, LQR) / 0.008 (PP), was 0.0065–0.0075.
- Rig 14:30–14:49: catch 1.2–2.0 s; balance θ1 rms PID 1.08°, **PP 0.85° (31 s until STOP)**, LQR 2.29° (chatters, 6 % at the limit). A 24° hand tap on the PID matches a simulated 0.010 N·m push (23°).
- Open fault: in 4 of 10 runs the arm did not move for a while although up to 12 V was commanded, always near θ0 = 0. Suspect a tight spot in the gearbox/coupling or a loose motor wire.
- `tools/report_sim_vs_rig.m` now uses the 250 rpm runs and a PID push (`figures/report_push_pid.png`); REPORT.md/.pdf updated. V5.5/ is a frozen copy of this state.

## 2026-12-12 – V5: less vibration while balancing (TA feedback)
- Rig recordings (2026-12-07) while balancing: the torque command flipped sign ~27 times/s and jumped ~2 N·m between 20 ms samples (u rms 1.5–1.6 N·m, at the 2 N·m limit 20–25 % of the time) – the vibration the TA saw. Cause: encoder-speed noise (one count = ~1.3 rad/s at 500 Hz) times the speed gains.
- New `p.hw.fcb` = 15 Hz: extra low-pass on the two speeds, used ONLY in BALANCE (block "speed low-pass (balance)" in the library's balance subsystem, `make_models.m`). The swing-up keeps the 25 Hz speeds (10–18 Hz on all speeds broke the catch).
- LQR: R = 1/τmax² → 4/τmax². K = [−2.86 −1.35 −27.6 −2.33] (was [−5.73 −2.16 −43.3 −3.67]). Same slow poles (−6.2 ± 4.1j, −10); the fast pole −48 → −28. ×6 and ×8 missed R1 (settling 1.01 / 1.04 s).
- Simulation (Furuta_M3_Sim, LQR, balance 4–8 s): torque step rms 0.62 → 0.077 N·m, u rms 0.54 → 0.19 N·m, θ1 rms unchanged (1.5°). PID 0.146 → 0.039, PP 0.247 → 0.052 N·m.
- M2: all three meet R1–R5, 36/36 plants stable. Loop margins with the 15 Hz filter: PID 50° / 31 ms, PP 56° / 40 ms, LQR 57° / 25 ms (LQR without filter: 71° / 35 ms; old LQR 78° / 24 ms).
- M3: all catch at 1.70 s, push recovery 3.9 / 4.0 / 3.8 s (PID was 2.4 s), e-stop and soft-limit pass. HIL code generates; COM4 set again after make_models.
- Rig 2026-12-13 (LQR): balanced 25.7 s, torque jumps −29 %, flips 25.7 → 17.4 /s, θ1 rms 4.8 → 5.7°. Much less than the simulated −88 %: the pendulum itself oscillates (±12° at ~1.5 Hz).
- Start voltage V0/V0k now fades in over the first `p.hw.Vramp` = 0.5 V of the command (was a step: 6.6 V jolt at every torque sign change). HIL and Furuta_M3_Sim. Sim: all three catch at 1.70 s and pass the push (1.0 V made PID fall). Flashed; rig test pending.
- Rig A/B (first 10 s of balance): 15 Hz filter cut torque jumps 30–37 % but raised θ1 sway (LQR 3.3 → 5.5°, PP 3.1 → 4.5° rms); Vramp changed nothing measurable. Test build: filter OFF (`p.hw.fcb` = 1e6), LQR R ×4 and Vramp kept. Flashed 2026-12-13.

## 2026-12-07 – V4, update 4: model with the measured motor
- `params.m`: R = 6.6 Ω, Ke = Kt = 1.39 V·s/rad, b_m = 0.29 N·m·s/rad (was 8 / 0.88 / 0.114), new `p.motor.Jm` = 1.0e-2 kg·m² (rotor through the gearbox, ±50 %), added to `p.I0`. Simscape plant: new "Motor rotor (Jm)" Inertia block on the motor shaft. M1 check: Simscape vs equations still agree to 1e-5 rad.
- Open-loop poles upright now 0, −29, −12.0, +11.1 (the motor pole was −1564: the arm is ~70× heavier than in the datasheet model).
- `p.tau_max` 0.2 → 1.2 N·m (half the measured stall torque 2.5 N·m). With 0.2 N·m every controller lost the pendulum from 10°.
- LQR weights: arm 15° → 20°, pendulum speed 200 → 100 °/s (the old ones left only 27 of 36 perturbed plants stable). M2: all three controllers meet R1–R5; LQR stable for all 36 plants (Jm 0.5–2×, m1 and l1 ±20 %), PID and PP 33.
- Swing-up retuned in simulation (the old torques swung the pendulum to only ~35°, the rig plateau seen as a model error): kE 10 → 30, E_ref 0.30 → 0.15·mgl, tau_swing 0.065 → 1.0, kp0 0.07 → 0.3, kick 0.1 → 0.5 N·m. Caught at 1.14 / 1.16 / 2.07 s for Jm ×0.5 / 1 / 1.5, arm within 115°.
- HIL: V0k 2.9 → 0.7 V (the measured friction voltage; 2.0–2.9 V was hand-tuned against the too-weak model). V0 = 3.3 V kept for starting.
- M3 push test 6 → 4.8 rad/s kick (PP and LQR lost the pendulum at 6 rad/s with the heavy arm). M3: all three catch at 1.16 s, recover from the push in ~0.7 s; e-stop and soft-limit tests pass. M1/M2/M3 figures regenerated.
- **Rig, first run with the new model:** the swing reached 163° and **BALANCE at 2.78 s**, but the arm had swung ±150° at up to ~7.5 rad/s and was at −179° at the catch → SAFE 40 ms later. Simulation with Ke ×0.8 reproduces the run-away for every kd/kp0: the swing-up's `+ b_m·θ0'` (outside the saturation) over-cancels a weaker real back-EMF = positive feedback on arm speed. Now `c.sup.b_m = 0.5·b_m` and E_ref back to 0.30·mgl: caught in 5 of 5 cases (Jm ×0.5/1, Ke ×0.65/0.8/1), arm within 119°. Nominal M3: caught at 2.85 s, arm 46°. Soft-limit test limit 60° → 30° (the arm no longer reaches 60°). Redeployed.
- **Rig, second run (run17):** clean swing-up, arm within ±72°, **BALANCE at 2.04 s** (θ1 = −3°), but the pendulum came in at ~6 rad/s, the LQR drove the arm to the motor's top speed (~7.9 rad/s at 12 V) and it fell past 45° after 0.2 s → swing → arm at 180° → SAFE. A least-squares fit of the swing-up data, θ0'' = 39.4·u − 9.4·θ0' (R² 0.84), gives I0 = 0.025 and b_m = 0.24: the arm is 2.5× heavier than the step test said (b_m agrees).
- `p.motor.Jm` 1.0e-2 → 2.5e-2. Poles upright 0, −12.3, −11.3, +11.1. `p.tau_max` 1.2 → 2.0 N·m (80 % of stall). R5 30° → 35° (with the heavy rotor and 12 V every design needs 29–31° for the 10° test; PID/PP poles unchanged). M2 robustness range Jm ×0.4–1.3 (the two estimates): all three controllers stable for all 36 plants; all meet R1–R5.
- Swing-up: tau_swing 1.0 → 1.5, catch_rate 6 → 4 rad/s (catch only a slow pendulum). Caught in 5 of 5 cases (Jm ×0.4/0.7/1/1.3, Ke ×0.8), arm within 76°. M3: catch at 2.72 s, arm 51°; push test 4.8 → 3.2 rad/s (LQR loses it at 3.8). Redeployed.
- **Rig, run18:** fast swing-up (arm ±47°), but the pendulum spun over the top 47 times at 8–9.5 rad/s (E_ref 0.30·mgl = 8.9 rad/s at upright, so the rig tracks its energy target well), never below catch_rate 4. E_ref 0.30 → 0.03·mgl (2.8 rad/s at upright). Simulation does NOT reproduce the rig's swing-up any more (it never reaches the top for any E_ref; likely the HIL's V0 = 3.3 V kick at each arm reversal is missing from M3_Sim), so the M3 figures are out of date.
- **Rig, run19: FIRST SWING-UP + BALANCE.** LQR, caught at 1.78 s, balanced until STOP at 20 s (17.1 s in BALANCE). θ1 rms 4.0°, max 12.5°; arm wanders −17…+39° (mean +13°); u rms 1.6 N·m, max 3.1. Saved as `recordings/rig_balance_20261207_run19.mat`, figure `figures/rig_swingup_balance_run19.png`.
- **Furuta_M3_Sim now matches the rig.** Three additions, all in the M3 simulation only (M1/M2 and the controllers unchanged):
  1. The ESP32's actuator chain in the simulated motor (`add_motor(..., true)`): off below Vmin, + start voltage V0/V0k (sampled every 2 ms), and the motor's friction voltage `p.motor.Vc` = 0.7 V.
  2. Pendulum bearing as Coulomb friction `p.b1c` = 2.5e-4 N·m (the measured decay was linear) instead of viscous b1: at swing speeds b1 took ~3× too much energy, and the simulated swing stalled at ~145°.
  3. Back-EMF braking `p.motor.kb` = 0.65 × Ke, fitted on the rig (least squares 0.67, replay of run19's commands 0.5–0.6, run16's run-away). The steady-speed Ke stays 1.39 (reason unknown, likely the L298N PWM). PID/PP/LQR stay stable with b_m ×0.5–1.
  - Result: E_ref 0.30 spins over the top at 8.1 rad/s (rig 8.6); E_ref 0.03 catches at 1.70 s (rig 1.78), see `figures/M3_rig_vs_sim.png`. M3 rerun: all three catch at 1.70 s and balance, recover from the 3.2 rad/s push (2.4–4 s, the balance now wobbles like the rig), e-stop and soft-limit tests pass. Not caught for Jm ×1.3 (arm past 180° → SAFE); Jm ×0.4/0.7 catch at 4.5/3.3 s.
- **Rig: all three controllers swing up and balance** (same supervisor, 20 s runs, stopped by STOP). Balance numbers from 1 s after the catch:

  | | catch | in BALANCE | θ1 rms / max | arm range | u rms / max |
  |---|---|---|---|---|---|
  | PID (run20) | 1.86 s | 18.2 s | 2.9° / 7.5° | −14…+30° | 1.6 / 2.7 N·m |
  | Pole placement (run23) | 1.32 s | 18.7 s | 3.1° / 8.7° | −13…+45° | 1.5 / 3.0 N·m |
  | LQR (run19) | 1.78 s | 18.3 s | 4.0° / 12.5° | −26…+39° | 1.6 / 3.1 N·m |

  Recordings in `recordings/rig_balance_20261207_*.mat`, figure `figures/rig_three_controllers.png` (one figure per run: `figures/rig_balance_{pid,pp,lqr}.png`), table `figures/rig_results.csv`. Run21 (PP) went to SAFE at 2.62 s with the arm at −15°: the e-stop input (D13 wire to GND) opened for a moment; wire re-seated. Run22: nothing moved (12 V / wiring after the D13 fix).
- **Rig push tests** (30 s, hand taps on the pendulum tip at ~10/17/24 s; tap strength not controlled). Recordings `recordings/rig_push_20261207_{pid,pp,lqr}.mat`, one figure per run: `figures/rig_push_{pid,pp,lqr}.png`.
  - PID: the tap at 10.9 s knocked the pendulum over; the supervisor swung it up and re-caught it in 1.9 s; balancing at the end. The other taps did not stand out from the normal wobble.
  - Pole placement: recovered from a tap near 10 s (θ1 17°). Knocked over at 13.9 s and re-caught in 0.4 s, but the arm stayed at +17…+122°; knocked over again at 19.0 s, the re-swing took the arm past 180° → SAFE (soft limit worked, motor off).
  - LQR: knocked over at 9.4 s, re-caught in 0.5 s; then recovered from taps with θ1 up to 19° and arm up to ±38°; balancing at the end.
  - Weak spot: after a fall the swing-up starts from wherever the arm is; with the arm already far off centre the arm centring (kp0) is too weak and the arm can reach the 180° limit.

## 2026-12-06 – V4, update 2: first rig wiring
- E-stop is hardware only (cuts the 12 V); D13 wired to GND. `WIRING.md` written.
- Both encoders read on the ESP32. Both were reversed against the dashboard twin: `dir0 = dir1 = −1` in `params.m`, rebuilt, checked by hand (twin follows the rig). `dirm` not checked yet.
- First START: the arm did not move. The swing-up kick asks for 0.12 V and pumping for ≤ 0.23 V; a ramp test measured the motor + L298N start voltage at 2.9–3.6 V. `Furuta_M3_HIL.slx` now adds `p.hw.V0 = 2.8 V` to every non-zero |V| (dead-zone compensation, block "+ start voltage V0"). COM4 saved in the model.
- Still no motion: the recording showed u = 0.015 for 0.1 s (2.9 V with V0), then exactly 0 (pendulum at rest = nothing to pump). Kick now 0.1 N·m for 0.2 s (3.6 V). Simulation: caught at 3.60 s, arm within 105° (was 3.55 s, 156°).
- Motor silent again after rewiring: new Arduino sketch `tools/rig_test/rig_test.ino` (pins, live encoders, motor test, ramp) to tell wiring from software; wiring fixed.
- Arm moved a bit, then the motor stalled and beeped (PWM whine): V0 2.8 → 3.3 V (mean breakaway), and |V| < `p.hw.Vmin` = 0.05 V now switches the motor off (block "off below Vmin").
- Still no swing-up: recording showed the kick u = +0.1 moved the arm to θ0 = −10° (should be +), so the motor was reversed and the pump removed energy. `dirm = −1`.

## 2026-12-07 – V4, update 3: first swing-up on the rig
- With `dirm = −1` the swing builds up on the rig (pendulum to ~60° from hanging in 4 s), but the arm drifted past 180° → SAFE at 5.3 s (the soft limit worked).
- Arm centring kp0 0.05 → 0.10. Simulation: caught at 3.60 s, arm within 93° (was 105°).
- Rig with kp0 0.10: arm stayed within 158°, but the swing only reached ~90° from hanging in 10 s (the arm sticks for a while when the command is small). Pump limit tau_swing 0.03 → 0.045. Simulation: caught at 1.86 s, arm within 111°.
- Rig with tau_swing 0.045: **swing-up reached upright, BALANCE at 9.76 s**, arm within 29°. Balance lost right away: from 10.2 s θ0 froze at 28.8° (the arm encoder dropped out again, loose connection), so the controller was blind to the arm.
- After more rewiring (motor power, then one and then both arm-encoder channels lost and fixed): arm swung ±125° and hit the 180° limit at 6.4 s. The arm moved at up to 5.4 rad/s, and V0 = 3.3 V (the breakaway voltage) was added even while moving, over-driving it. Friction compensation is now two-level: V0 = 3.3 V while the arm is still, `p.hw.V0k` = 2.0 V (estimate) once |θ0'| > 0.5 rad/s (blocks "arm moving?", "V0 (still)", "V0k (moving)").
- V0k = 2.0 V: arm only ±10°, swing stuck at ~50° from hanging for 20 s (too little drive). V0k → 2.6 V.
- V0k = 2.6 V: arm ±58°, swing grew to ~80° from hanging and levelled off (arm centring 0.1·θ0 ≈ 0.09 N·m at 50° outweighs the 0.045 N·m pump). kp0 0.10 → 0.07 (simulation: caught at 1.87 s, arm 128°).
- kp0 0.07: arm ±85°, swing still levelled off at ~85° from hanging. Pump limit tau_swing 0.045 → 0.065 (simulation: caught at ~1.6 s, arm 132°).
- tau_swing 0.065 on the rig: still levelled off at 80–95°.
- **b1 measured** (free swing from ~85°, motor off, 25 peaks): T = 2.15 s → b1 = 7.3e-5 N·m·s/rad (estimate was 5e-5); the decay is nearly linear (Coulomb-like, ~2.5e-4 N·m), so 7.3e-5 is the equivalent viscous value. Period 0.560 s (model 0.546 s). With it the simulation also no longer catches at E_ref 0.2·mgl, which explains the rig. E_ref → 0.3·mgl (simulation: caught at 1.60 s, arm 139°).
- Rig with E_ref 0.3: still ~85°, arm only ±60° (simulation swings it to 139°), so the arm is under-driven on the rig. V0k 2.6 → 2.9 V.
- V0k 2.9 V: arm up to ±150–190° (SAFE at 19.7 s), swing still only 88–101°. In the pump law the arm terms (kp0·θ0, kd·θ0') sit inside the ±tau_swing limit, so beyond ~50° of arm they use up the whole limit and pumping stops. Tried limiting only the pump term: in simulation it caught for just 1 of 11 settings, so reverted. Current HIL = the settings of the previous line with V0k 2.9 V.
- **Motor measured** (`tools/motor_id/motor_id.ino`, voltage steps 5–12 V both ways, Allen key removed; `recordings/motor_id_20261207_005036.mat`; 12 of 14 steps clean, 2 had the arm held back mid-sweep). Winding R = 6.6 Ω (multimeter; model 8). Steady speed vs commanded voltage: Ke_eff = 1.39 V·s/rad (model 0.88), friction ≈ 0.7 V, 12 V no-load ≈ 78 rpm (datasheet 130). Time constant ≈ 0.035 s → b_m = Ke²/R ≈ 0.29 and J_eff ≈ 1e-2 kg·m²: the motor rotor seen through the gearbox (× N²) is far heavier than the arm itself (2.2e-5), and the model had no rotor inertia (now in params.m, update 4).
- New: `tools/rig_test/rig_test.ino` (pins, live encoders, motor test, ramp), `tools/motor_id/motor_id.ino` + `motor_id_fit.m`. The arm encoder wires are now soldered (they dropped out many times before).
- Dashboard: STOP now connects to the ESP32 and shows the live angles with the motor off (before, only START connected, and it also started the controller); default port COM4.

## 2026-12-06 – V4, update 1: weighed parts and the real Allen key
- Weighed: holder + brass coupler 23 g, encoder 82 g, Allen key 24 g, blue coupler 9 g. `fix_urdf_v2.m` uses them as part masses (arm 105 g, pendulum 33 g); `p.arm_weighed` / `p.pend_weighed` removed.
- The real key is 118.15 × 33.4 mm (CAD 87.6 × 28.3); `fix_urdf_v2.m` stretches the CAD key to it (24 g → 7940 kg/m³, steel).
- New TA parameters: m1 33.0 g, l1 32.0 mm, L0 59.7 mm, J1 4.43e-5, J0 2.2e-5. Upright pole +16.4 rad/s.
- M1: 4e-5 / 1.2e-4 rad. M2: same design, all pass R1–R5, PM 51° / 57° / 70°, 36/36 plants; caught up to 32° / 35° / 35°.
- M3: caught at 2.08 s, but the arm swings to 160° (soft limit 180°). Push rescaled to 0.0094 N·m; recovered in 0.44–0.59 s, peak up to 11.9 V.
- Dashboard: STOP now releases the dashboard e-stop (before, after an E-STOP nothing brought it out of SAFE); samples every 20 ms and redraws at 10 frames/s only what changed, so the simulation runs at ~0.9× real time instead of 0.6× and the buttons react at once; RECORD is red while recording; no timer warning on PUSH.
- Pendulum bearing friction b1 = 5e-5 N·m·s/rad (estimate) in the Simscape joint, `furuta_eom.m` and `linear_model.m` (before: 0, the pendulum swung forever after STOP). M1 still 3.8e-5 / 1.1e-4 rad. M2: all pass, PM 51° / 57° / 70°.
- Swing-up retuned for it: E_ref 0.2·m1·g·l1, kp0 0.05 → caught at 3.55 s, arm within 156° (caught for b1 up to 5e-5, not 1e-4).
- **The 118 mm key does not fit the CAD:** hanging, it would go 28.4 mm into the box top.
- Motor bracket raised 35 mm in the model (`raise` in `fix_urdf_v2.m`, `p.cad.arm_xyz` z = 117.4 mm): the hanging key clears the box by 6.6 mm. The real bracket must be reprinted 35 mm taller. Dashboard twin height limit 0.25 m.

## 2026-12-06 – V4: the new rig (5 mm Allen-key pendulum)
- New CAD: vertical motor in a printed bracket on an MDF box, printed encoder holder as the arm, 5 mm steel Allen key in an aluminium coupler as the pendulum.
- `cad/furuta.urdf` made from the SolidWorks export by `tools/fix_urdf_v2.m`:
  - **Axes:** joint axes taken from the parts (the export had fixed joints, axis 0 0 0).
  - **Masses:** per-part materials. The holder and encoder are estimates; set `p.arm_weighed` / `p.pend_weighed` in `params.m` once weighed.
  - **Frames:** as in V3.
- New TA parameters: m1 25.4 g, l1 21.4 mm, L0 58.1 mm. Upright pole +17.4 rad/s (V3: +11.6).
- The bent key has a product of inertia, so h = m1·L0·l1 + Iyz and I0 gets + Iyy (`params.m`), and `furuta_eom.m` uses Ja in the sin² terms. M1 Simscape vs equations: 2e-5 rad (1 rad without these terms).
- The arm-frame position on the base is now in `params.m` (`p.cad.arm_xyz`, `p.cad.arm_rpy`), used by `make_models.m` and the dashboard twin.
- M2: same design poles and weights as V3; all three controllers pass R1–R5, PM 47° / 52° / 75°, 36/36 plants. PID Kp 2.81 Ki 37.3 Kd 0.0395 Ka −0.042 Kb −0.018.
- M3: swing-up unchanged, caught at 2.16 s, arm within 86°. Push scaled to 0.0035 N·m (the same speed kick as V3's 0.006): recovered in 0.26–0.56 s, peak 6.6–7.9 V.
- CAD check: the hanging key clears the box top by only 2.4 mm.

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
