/*
  board_check.ino  -  test the sensor board while you build it
  Open Serial Monitor (115200) or Serial Plotter.

  Every 0.2 s prints, for FSR 1 (A0), flex (A1), FSR 2 (A2):
     volts, noise (counts, std of 50 reads) and a status word
  Commands (Serial Monitor, Newline):
     s   sweep both servos (D5, D6 opposite)   (watch the noise while they move)
     n   servo to 90 (neutral)
     p   toggle plotter-only output

  Good results
     FSR at rest : ~0.00 V, noise < 1     pressing raises it smoothly
     Flex flat   : ~2-2.5 V (22k), noise < 1, changes when bent
     Noise > 3   : loose joint / missing 0.1 uF capacitor / servo noise on 5 V
*/

#include <Servo.h>

const uint8_t PINS[3] = {A0, A1, A2};
const char*   NAMES[3] = {"FSR1", "Flex", "FSR2"};
Servo servo, servo2;     // D5, D6
bool plotOnly = false;

void measure(uint8_t pin, float &mean, float &sd) {
  analogRead(pin);
  long s = 0, s2 = 0;
  for (int i = 0; i < 50; i++) { int v = analogRead(pin); s += v; s2 += (long)v * v; }
  mean = s / 50.0;
  sd = sqrt(max(0.0, s2 / 50.0 - mean * mean));
}

const char* status(uint8_t ch, float m, float sd) {
  if (sd > 3)    return "NOISY";
  if (m > 1015)  return "5V?-resistor-missing";
  if (ch == 1) {                       // flex: should sit mid-range
    if (m < 10)  return "0V-check-flex-wiring";
    return "OK";
  }
  if (m < 10)    return "OK-at-rest(press-it)";
  return "PRESSED";
}

void sweep() {
  int path[] = {90, 160, 20, 90};
  for (int k = 0; k < 3; k++) {
    int a = path[k], b = path[k + 1], st = b > a ? 2 : -2;
    for (int x = a; x != b; x += st) { servo.write(x); servo2.write(180 - x); delay(15); }
  }
  servo.write(90); servo2.write(90);
}

void setup() {
  Serial.begin(115200);
  servo.attach(5); servo.write(90);
  servo2.attach(6); servo2.write(90);
  Serial.println(F("# board_check: s = sweep servo, n = neutral, p = plotter-only"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') { Serial.println(F("# sweeping servo...")); sweep(); }
    if (c == 'n') { servo.write(90); servo2.write(90); }
    if (c == 'p') plotOnly = !plotOnly;
  }
  for (uint8_t ch = 0; ch < 3; ch++) {
    float m, sd; measure(PINS[ch], m, sd);
    Serial.print(NAMES[ch]); Serial.print(F("_V:")); Serial.print(m * 5.0 / 1023, 3);
    Serial.print(' ');
    if (!plotOnly) {
      Serial.print(NAMES[ch]); Serial.print(F("_noise:")); Serial.print(sd, 1);
      Serial.print(F(" [")); Serial.print(status(ch, m, sd)); Serial.print(F("]  "));
    }
  }
  Serial.println();
  delay(200);
}
