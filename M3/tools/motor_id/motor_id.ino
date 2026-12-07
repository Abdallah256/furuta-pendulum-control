// motor_id.ino  -  measures the arm motor (GA25-370 + L298N) for params.m
//
// Voltage steps: for each voltage the arm is first moved to one end (-135 deg or +135 deg),
// then the voltage is applied until the arm has turned 270 deg (or 1.5 s), then the motor
// is braked. The arm angle is logged every 2 ms and printed after each step.
// motor_id_fit.m (MATLAB) reads the log and fits steady speed and time constant.
//
// BEFORE: take the Allen key (pendulum) out of its coupler, so the arm turns alone.
// Reset the ESP32 with the arm at its centre (the angle is 0 there). 12 V ON, arm clear.
// Serial 115200: send 'g' to start. The arm swings between -135 and +135 deg.
// Voltages are COMMANDED volts (duty x 12 V), the same as the HIL model uses.

const int ENA = 27, IN1 = 18, IN2 = 19, EA = 32, EB = 33;
const float CPR0 = 2877;                       // params.m: 11 x 4 x gear ratio
const int8_t Q[4][4] = {{0,-1,1,0},{1,0,0,-1},{-1,0,0,1},{0,1,-1,0}};
volatile long c0 = 0;  volatile uint8_t s0;
void IRAM_ATTR isr() { uint8_t n = 2*digitalRead(EA) + digitalRead(EB); c0 += Q[s0][n]; s0 = n; }

const float VOLTS[] = {5, 6, 7, 8, 9, 10, 12};   // 4 V is at breakaway: too slow for the safety check
const int NV = sizeof(VOLTS) / sizeof(VOLTS[0]);
const int NLOG = 750;                          // 1.5 s at 2 ms
long logc[NLOG];

float deg() { return c0 * 360.0 / CPR0; }
void motor(int dir, float volts) {             // dir +1/-1, 0 = coast
  digitalWrite(IN1, dir > 0);  digitalWrite(IN2, dir < 0);
  analogWrite(ENA, dir ? (int)constrain(volts * 255 / 12, 0, 255) : 0);
}
void brake() { digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH); analogWrite(ENA, 255); delay(300); motor(0, 0); }

void moveTo(float target) {                    // slow move to an end, 5 V
  unsigned long t = millis();  long c = c0;
  while (fabs(deg() - target) > 4 && millis() - t < 4000) {
    motor(deg() < target ? 1 : -1, 5);  delay(2);
    if (millis() - t > 500 && labs(c0 - c) < 5) break;  // not counting: stop (checked after the step)
  }
  brake();  delay(500);
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); motor(0, 0);
  pinMode(EA, INPUT_PULLUP); pinMode(EB, INPUT_PULLUP);
  s0 = 2*digitalRead(EA) + digitalRead(EB);
  attachInterrupt(digitalPinToInterrupt(EA), isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EB), isr, CHANGE);
  Serial.println("READY - Allen key removed, arm centred at reset, 12 V on. Send g");
}

void loop() {
  if (Serial.read() != 'g') return;
  for (int k = 0; k < NV; k++) {
    for (int dir = 1; dir >= -1; dir -= 2) {
      moveTo(-135 * dir);                      // start from the far end
      long start = c0;  int n = 0;
      unsigned long t0 = micros();
      motor(dir, VOLTS[k]);
      while (n < NLOG) {
        while (micros() - t0 < (unsigned long)n * 2000) {}
        logc[n++] = c0;
        if (labs(c0 - start) > CPR0 * 270 / 360) break;
        if (n == 150 && labs(c0 - start) < 5) break;     // 0.3 s and no counts: encoder not working
      }
      brake();
      if (labs(c0 - start) < 5) {                         // never drive blind (the arm could wrap its cables)
        Serial.println("ABORT: the arm encoder did not count. Check its wiring (rig_test.ino, 'e').");
        Serial.println("DONE");
        return;
      }
      Serial.printf("STEP %.1f %d %d\n", VOLTS[k], dir, n);
      for (int i = 0; i < n; i++) Serial.printf("%ld\n", logc[i] - start);
      Serial.println("END");
    }
  }
  moveTo(0);
  Serial.println("DONE");
}
