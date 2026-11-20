# Furuta Pendulum – What to Open for the TA

Step-by-step instructions for showing Milestones 1 and 2 yourself, starting from opening MATLAB. The steps follow the order of the marking rubric. For what to **say** on each screen, use `PRESENTATION_GUIDE.pdf`.

---

## 0. Start MATLAB and go to the project folder

**Step 0.1.** Press the **Windows key**, type **MATLAB**, and click **MATLAB R2025b**. Wait until the Command Window shows `>>`.

**Step 0.2.** Click the **address bar** at the top, above the *Current Folder* panel on the left. Paste this path and press **Enter**:

```
D:\ASU\Senior\Fall 26\MCT414 - Modern control\Project\sha3boly modern control M1 M2\V2
```

The Current Folder panel should now list `M1_model.m`, `M2_control.m`, `demo_balance.m`, `Furuta_OpenLoop.slx` and the other project files.

**Step 0.3.** In the Command Window, type the line below and press **Enter**. It clears old variables and plots, and keeps the output compact.

```
clear; close all; clc; format compact
```

**Step 0.4 (optional).** Open `PRESENTATION_GUIDE.pdf` from the same folder on a second screen or your phone, as your script.

> **How to run a section:** in a `.m` file, click anywhere inside a block that starts with `%%`, then press **Ctrl+Enter**. Only that block runs.

---

## 1. Pendulum model (1 mark)

1. In the Current Folder panel, double-click **`params.m`** to show the parameters, which come from our CAD and the GA25-370 motor datasheet.
2. Double-click **`Furuta_OpenLoop.slx`**. Simulink opens, and `setup_workspace` runs by itself and loads `p`, `c` and `x0`.
   - Point out the input **Motor torque tau** and the output **x = [θ0, θ0', θ1, θ1']**.
   - Double-click the block **Furuta pendulum (Simscape)** to see the CAD bodies, the two joints and gravity. Use the **up arrow** at the top-left of the canvas to go back.
3. Press the green **Run** button in the *Simulation* tab. The **Multibody Explorer** window opens and shows the CAD model.
   - The run takes a fraction of a second. To watch it, press **⏮** and then **▶** in the Explorer.
   - The pendulum starts 10° from upright and falls over: **the upright position is unstable**.
   - If the window doesn't show up, click it on the taskbar.

## 2. Open-loop validation (0.5 mark)

1. Double-click **`M1_model.m`**.
2. Run its three sections one at a time with **Ctrl+Enter**:
   - **Section 1** prints `A`, `B`, `C`, `D` and the poles 0, 0, ±11.6. The **+11.6** is why upright is unstable.
   - **Section 2 (Test 1)**: a figure shows the pendulum swinging about the hanging position, with Simscape and our equations on top of each other. **Hanging is stable and oscillates.** The Command Window prints the difference (2.4e-03 rad).
   - **Section 3 (Test 2)**: the pendulum falls from 2° off upright. Three curves (Simscape, equations, linear TA model) agree while the angle is small.

## 3. Stability analysis (0.5 mark)

1. Double-click **`M2_control.m`**.
2. Run **Section 1**. It prints:
   - `poles_upright` = 0, −73.5, −10.7, **+10.9** (unstable);
   - `poles_hanging` = 0, −73.1, −0.12 ± 10.8j (stable).
3. Run **Section 2**. It prints `rank_controllability = 4` and `rank_observability = 4`, so the system is fully controllable and observable.

## 4. Three controllers (1 mark)

1. Double-click **`controllers.m`** to show how each controller is designed: the PID, the pole placement, and the LQR with Bryson's weights.
2. Back in `M2_control.m`, run the remaining sections one by one with **Ctrl+Enter**. Clicking **Run** in the *Editor* tab instead runs the whole file, which takes about a minute.
   - **Section 3** prints the gains and the closed-loop poles of all three controllers. All the poles have negative real parts, which is the justification.
   - **Section 4** shows the margins figure and prints the margins table (phase margins 51°, 59° and 99°).
   - **The rest** shows the step and tap test figures, plus the results, requirements and robustness tables (36/36 stable plants).

## 5. Live 3D demo: each controller balancing

1. Double-click **`demo_balance.m`**.
2. Run **Section 0**. It opens `Furuta_ClosedLoop.slx` and sets each run to 10 s, starting 20° from upright.
3. Run **Section 1 (PID)**. The Multibody Explorer opens and plays in real time for 10 s, then a plot appears.
   - The pendulum stays up, but the arm keeps turning.
   - In the Explorer, press **Iso** and then **Fit** if the view is too small.
4. Run **Section 2 (pole placement)** and **Section 3 (LQR)**. Both hold the pendulum up and bring the arm back to 0.
5. Optional: run **Section 4** to tap the pendulum while it's balanced.

To show the closed-loop diagram itself, click the `Furuta_ClosedLoop` window. It shows the 3 controllers, the `ctrl` switch, the torque limit, the motor and the comment notes.

## 6. Bonus: swing-up

1. Double-click **`Furuta_SwingUp.slx`** and press **Run**.
2. In the Multibody Explorer, press **⏮** and then **▶**. The pendulum swings up from hanging and is caught upright after about 1.8 s.

---

## When you close

If Simulink asks **"Save changes to Furuta_ClosedLoop?"**, click **No**. The demo only changed the run time and the playback speed, and the saved files should stay as they are.

## If something goes wrong

| Problem | Fix |
|---|---|
| *Unrecognized function or variable* `p`, `c` or `x0` | You're not in the `V2` folder. Repeat step 0.2. |
| The 3D window doesn't appear | Look for **Multibody Explorer** on the taskbar. |
| MATLAB is very slow or crashes | Check that drive C: still has a few GB free. |
