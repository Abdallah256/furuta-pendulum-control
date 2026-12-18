// rig_test.ino  -  Furuta rig hardware test (no MATLAB / Simulink involved)
//
// Tells a wiring/hardware problem apart from a software problem: if a test fails HERE,
// the problem is in the wiring or the parts, not in the Simulink model.
//
// Arduino IDE: board "ESP32 Dev Module", port COM4. Upload, then open
// Tools > Serial Monitor at 115200 baud and type a letter + Enter:
//
//   p  pin states once (encoder A/B levels, D13)
//   e  encoders live: arm and pendulum angle, counts, edges (5x per second). Any key stops.
//      Turn the arm / pendulum BY HAND (12 V can be off).
//   m  motor test (12 V ON, arm clear): 5.6 V for up to 0.5 s each way, stops early if the
//      arm passes 45 deg. Prints how far the arm encoder moved.
//   r  start-voltage ramp (12 V ON): raises the voltage until the arm moves ~2.5 deg, each way.
//   s  stop the motor (it is also stopped after every test)
//
// Pins = params.m section 5 / WIRING.md.

const int ENA = 27, IN1 = 18, IN2 = 19, ESTOP = 13;
const int A0P = 32, B0P = 33;          // arm (motor) encoder
const int A1P = 25, B1P = 26;          // pendulum encoder
const float CPR0 = 1496, CPR1 = 2400;  // counts per revolution (x4), params.m (arm: 1496 for the 250 rpm motor, 2877 for the 130 rpm one)

// x4 quadrature: Q[prev][new], state = 2*A + B
const int8_t Q[4][4] = {{0,-1,1,0},{1,0,0,-1},{-1,0,0,1},{0,1,-1,0}};
volatile long c0 = 0, c1 = 0, e0 = 0, e1 = 0;   // counts and raw edge totals
volatile uint8_t s0, s1;

void IRAM_ATTR isr0() { uint8_t n = 2*digitalRead(A0P) + digitalRead(B0P); c0 += Q[s0][n]; s0 = n; e0++; }
void IRAM_ATTR isr1() { uint8_t n = 2*digitalRead(A1P) + digitalRead(B1P); c1 += Q[s1][n]; s1 = n; e1++; }

void motor(int dir, int duty) {          // dir +1 / -1 / 0, duty 0..255 (x 12 V / 255)
  digitalWrite(IN1, dir > 0);  digitalWrite(IN2, dir < 0);  analogWrite(ENA, dir ? duty : 0);
}

bool keyPressed() { if (!Serial.available()) return false; while (Serial.available()) Serial.read(); return true; }

void pins() {
  Serial.printf("ARM  A(D32)=%d B(D33)=%d   PEND A(D25)=%d B(D26)=%d   D13=%d (0 = grounded, OK)\n",
    digitalRead(A0P), digitalRead(B0P), digitalRead(A1P), digitalRead(B1P), digitalRead(ESTOP));
  Serial.println("  At rest each encoder pin can be 0 or 1 (depends on the shaft position). Use 'e' to see them change.");
}

void encoders() {
  Serial.println("Encoders live - turn the arm and the pendulum by hand. Any key stops.");
  long e0s = e0, e1s = e1;
  delay(100);  keyPressed();             // drop the Enter that followed the 'e'
  while (!keyPressed()) {
    Serial.printf("ARM %8.1f deg  count %6ld  edges %6ld  |  PEND %8.1f deg  count %6ld  edges %6ld\n",
      c0 * 360.0 / CPR0, c0, e0 - e0s, c1 * 360.0 / CPR1, c1, e1 - e1s);
    delay(200);
  }
  Serial.println("  edges stay 0 while turning = that encoder gets no signal (power, GND or A/B wire).");
  Serial.println("  edges grow but count stays ~0 = only one channel (A or B) works.");
}

void motorTest() {
  Serial.println("Motor test: 5.6 V, up to 0.5 s each way (stops at 45 deg).");
  for (int dir = 1; dir >= -1; dir -= 2) {
    long start = c0, e = e0;  unsigned long t = millis();
    motor(dir, 120);
    while (millis() - t < 500 && labs(c0 - start) < CPR0 / 8) delay(1);
    motor(0, 0);
    delay(300);
    Serial.printf("  dir %+d: arm moved %6.1f deg (%ld counts, %ld edges)\n",
      dir, (c0 - start) * 360.0 / CPR0, c0 - start, e0 - e);
    delay(700);
  }
  Serial.println("  Both ~0 and the motor was SILENT = no power at the motor: 12 V, L298N, OUT1/OUT2, ENA/IN1/IN2, common GND.");
  Serial.println("  Both ~0 but the motor SPUN/HUMMED = the arm encoder is not counting.");
  Serial.println("  Moves both ways = motor, driver and arm encoder all OK.");
}

void ramp() {
  Serial.println("Ramp: raising the voltage until the arm moves ~2.5 deg.");
  for (int dir = 1; dir >= -1; dir -= 2) {
    long start = c0;  int duty;
    for (duty = 0; duty <= 255; duty++) {
      motor(dir, duty);  delay(60);
      if (labs(c0 - start) >= 20) break;
    }
    motor(0, 0);
    if (duty > 255) Serial.printf("  dir %+d: NO MOVEMENT up to 12 V\n", dir);
    else Serial.printf("  dir %+d: moved at duty %d/255 = %.2f V\n", dir, duty, duty * 12.0 / 255);
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT);  pinMode(IN2, OUTPUT);  motor(0, 0);
  pinMode(A0P, INPUT_PULLUP);  pinMode(B0P, INPUT_PULLUP);
  pinMode(A1P, INPUT_PULLUP);  pinMode(B1P, INPUT_PULLUP);
  pinMode(ESTOP, INPUT_PULLUP);
  s0 = 2*digitalRead(A0P) + digitalRead(B0P);  s1 = 2*digitalRead(A1P) + digitalRead(B1P);
  attachInterrupt(digitalPinToInterrupt(A0P), isr0, CHANGE);  attachInterrupt(digitalPinToInterrupt(B0P), isr0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(A1P), isr1, CHANGE);  attachInterrupt(digitalPinToInterrupt(B1P), isr1, CHANGE);
  delay(500);
  Serial.println("\nFuruta rig test.  p = pins, e = encoders live, m = motor test, r = start-voltage ramp, s = stop");
}

void loop() {
  if (!Serial.available()) return;
  char k = Serial.read();
  switch (k) {
    case 'p': pins(); break;
    case 'e': encoders(); break;
    case 'm': motorTest(); break;
    case 'r': ramp(); break;
    case 's': motor(0, 0); Serial.println("motor off"); break;
    default: return;              // Enter / newline etc.
  }
  Serial.println("\np = pins, e = encoders live, m = motor test, r = ramp, s = stop");
}
