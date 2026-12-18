# Wiring – Furuta rig (ESP32 DevKit 30-pin + L298N + GA25-370 + 600 ppr encoder)

Board: classic ESP32 DevKit V1, 30 pins, USB-C (CH340). Pin labels as printed on the board ("D32" = GPIO 32).
Pins match `params.m` section 5 (`p.hw.pin`) and the built `Furuta_M3_HIL.slx`.
**Wire with the 12 V supply OFF. All grounds are connected together.**

## 1. ESP32 pins

| ESP32 pin | Wire to | Signal |
|---|---|---|
| **D32** | Motor encoder **A** | arm angle θ0 |
| **D33** | Motor encoder **B** | arm angle θ0 |
| **D25** | Pendulum encoder **A** | pendulum angle θ1 |
| **D26** | Pendulum encoder **B** | pendulum angle θ1 |
| **D27** | L298N **ENA** (remove the ENA jumper) | PWM 1 kHz, duty = \|V\|/12 |
| **D18** | L298N **IN1** | direction |
| **D19** | L298N **IN2** | direction |
| **D13** | a plain wire to **GND** (always) | open = SAFE, so it must stay grounded (see section 5) |
| **3V3** | Motor encoder **VCC** | 3.3 V supply for the Hall sensors |
| **VIN** | Pendulum encoder **VCC** | ≈5 V from USB (encoder needs 5–24 V) |
| **GND** (both) | L298N GND, both encoder GNDs, e-stop | common ground |
| USB-C | Laptop | power + serial 115200 to the dashboard (COM11 on our laptop; check Device Manager) |

Not used (leave free): D12, D2, D15, D5, D0 (boot pins), TX0/RX0 (USB serial), D34/D35/VP/VN (input-only, no pull-up).

## 2. L298N

| L298N terminal | Wire to |
|---|---|
| +12V | 12 V supply **+**, **through the e-stop's power contact** |
| GND | 12 V supply **−** and ESP32 GND |
| 5V | nothing (keep the 5V-regulator jumper ON) |
| ENA | ESP32 D27 (**ENA jumper removed**) |
| IN1 / IN2 | ESP32 D18 / D19 |
| OUT1 / OUT2 | motor power wires (M+ / M−) |
| ENB, IN3, IN4, OUT3, OUT4 | not used |

## 3. Motor GA25-370 (6 wires, typical colours, check your label)

| Motor wire | Wire to |
|---|---|
| Red (M+) | L298N OUT1 |
| White (M−) | L298N OUT2 |
| Blue (encoder VCC) | ESP32 **3V3** |
| Black (encoder GND) | ESP32 GND |
| Yellow (A) | ESP32 D32 |
| Green (B) | ESP32 D33 |

Power the Hall encoder from **3V3**, not 5 V: its outputs go up to its supply voltage, and the ESP32 pins take 3.3 V max.
**Not from the L298N 5V pin either:** that 5 V comes from the 12 V, so the e-stop would switch the encoder off and the
arm angle would be lost (wrong θ0 after every e-stop).

## 4. Pendulum encoder (YT06-OP-600B-5-24V-2M: 600 ppr optical, 5–24 V; colours from its label)

| Encoder wire | Wire to |
|---|---|
| Red (VCC) | ESP32 **VIN** (5 V) |
| Black (0V) | ESP32 GND |
| Green (A) | ESP32 D25, + **2.2–4.7 kΩ pull-up to 3V3** |
| White (B) | ESP32 D26, + **2.2–4.7 kΩ pull-up to 3V3** |
| Shield (bare, label "NC") | GND at the ESP32 end only |

**Check the output type BEFORE connecting A/B to the ESP32** (multimeter, DC volts): power the encoder
(red to VIN, black to GND), leave green/white free, turn the shaft slowly and measure green → GND.
- Reads ~0 V or floats/jumps without settling at 5 V → **open collector**: use the pull-ups to 3V3 as in the table.
- Clicks between 0 V and ~5 V → **voltage output**: do NOT use pull-ups; feed each of A/B through a divider
  (1 kΩ from the encoder wire to the pin, 2 kΩ from the pin to GND → 3.3 V max).

The outputs are open collector: they only pull to GND, so they are safe on 3.3 V pins.
The model also turns on the ESP32's internal pull-ups, but they are weak (~45 kΩ); the external ones
give clean edges at fast swings. **Never pull A/B up to 5 V.**
(If your encoder is a push-pull/5 V-output type instead, add a voltage divider or level shifter.)

## 5. E-stop

Hardware only: the e-stop button (NC) is in series with the **12 V +** line to the L298N. Pressing it cuts
the motor power, whatever the software does.

- **D13 is wired straight to GND** and stays there. The model reads D13 as "e-stop pressed" when it is open
  (internal pull-up), so a loose D13 keeps the board in SAFE. No rebuild needed.
- The ESP32 runs on USB, so it **keeps running** when the 12 V is cut: the controller still thinks it is in
  RUN and still commands a voltage. **Before releasing the e-stop, press STOP (or E-STOP) on the dashboard**
  so the mode is IDLE/SAFE, otherwise the motor jumps the moment the 12 V comes back.
- The dashboard's E-STOP button is the software stop (Stateflow → SAFE, u = 0); the arm soft limit also
  sends it to SAFE.

## 6. First power-up checks

1. 12 V OFF, USB in. Dashboard → Source ESP32, port COM11 (or whatever Device Manager shows) → STOP → mode IDLE.
2. Turn the arm by hand counter-clockwise (seen from above): θ0 must go **+**. Lift the pendulum toward upright: θ1 must go to **0**.
   Wrong sign → flip `dir0` / `dir1` in `params.m`, run `make_models('M3')`, rebuild.
3. Reset the ESP32 with the pendulum **hanging at rest** (θ1 starts at π).
4. 12 V ON (e-stop released), hand on the e-stop, START. If the arm kicks the wrong way, flip `dirm` and rebuild.
