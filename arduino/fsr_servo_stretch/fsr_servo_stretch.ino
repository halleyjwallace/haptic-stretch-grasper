/*
  fsr_servo_stretch.ino
  One QuadStretcher-style tactor: Grove Servo driven by an FSR-400,
  and also accepting the QuadStretcher Unity serial protocol.
  Board: Arduino Nano Every (also works on UNO / Nano)

  WIRING
    Servo (Grove cable):  yellow -> D5 (signal)   red -> 5V   brown/black -> GND
    FSR:  D7 -- FSR -- A0 -- 10k -- GND
          (D7 is set HIGH in code and powers the FSR - it only needs ~0.5 mA,
           so the servo can have the 5V pin to itself)
    49E Hall sensor (flat printed face toward you, legs down: 1 2 3):
          pin 1 VCC -> 3V3    pin 2 GND -> GND    pin 3 OUT -> A1
    (No DRV8833 needed for the servo.)

  BEHAVIOUR
    FSR mode (default ON): no force -> 90 deg (neutral).
      More force -> angle moves toward 90 + 70 = 160 deg (like QuadStretcher's
      90 + gain * magnitude * 70 mapping).
    Serial @115200, Newline:
      t1p120   move tactor 1 to 120 deg (QuadStretcher format, 20..160)
      t0p090   all tactors to neutral
      t0p200   detach servo (relax, same as QuadStretcher on quit)
      m        toggle FSR mode on/off
      t        re-tare FSR (no touch!)
      h        re-zero Hall sensor (move magnet far away first)
    Data line every 50 ms:  ms, fsrRaw, fsrDelta, angle, hallRaw, hallDelta, disp_mm
*/

#include <Servo.h>

const uint8_t PIN_SERVO = 5;
const uint8_t PIN_FSR   = A0;
const uint8_t PIN_FSR_PWR = 7;   // powers the FSR divider
const uint8_t PIN_HALL  = A1;    // 49E analog output

// ---- Hall -> displacement calibration (PLACEHOLDER - replace with your data) ----
// Move the magnet in known steps (calipers), note |hallDelta| at each, fill in below.
// Must be sorted by HALL_CAL_DELTA ascending (far = small delta, close = large delta).
const int   HALL_CAL_N = 5;
const int   HALL_CAL_DELTA[HALL_CAL_N] = {   5,   20,   60,  150,  300 };
const float HALL_CAL_MM   [HALL_CAL_N] = { 15.0, 10.0,  6.0,  3.0,  1.0 };

const int NEUTRAL   = 90;    // QuadStretcher neutral
const int ANGLE_MIN = 20;    // QuadStretcher clamps 20..160
const int ANGLE_MAX = 160;
const int STRETCH_SIGN = +1; // -1 to stretch the other way (toward 20 deg)

const int FSR_DEADBAND = 20;   // ADC counts above baseline treated as "no force"
const int FSR_FULL     = 700;  // counts above baseline = full stretch
const float SMOOTH     = 0.3;  // 0..1, lower = smoother/slower response

Servo servo;
bool  fsrMode = true;
int   fsrBaseline = 0;
float fsrFilt = 0;
int   hallBaseline = 0;
float hallFilt = 0;
int   angle = NEUTRAL;
unsigned long lastSample = 0;

void setAngle(int a) {
  angle = constrain(a, ANGLE_MIN, ANGLE_MAX);
  if (!servo.attached()) servo.attach(PIN_SERVO);
  servo.write(angle);
}

void tareFsr() {
  long sum = 0;
  for (int i = 0; i < 32; i++) { sum += analogRead(PIN_FSR); delay(2); }
  fsrBaseline = sum / 32;
  fsrFilt = fsrBaseline;
  Serial.print(F("# FSR baseline = ")); Serial.println(fsrBaseline);
  if (fsrBaseline > 100)
    Serial.println(F("# WARNING: baseline high - check the 10k resistor A0->GND, and don't touch the FSR"));
}

void tareHall() {
  long sum = 0;
  for (int i = 0; i < 32; i++) { sum += analogRead(PIN_HALL); delay(2); }
  hallBaseline = sum / 32;
  hallFilt = hallBaseline;
  Serial.print(F("# Hall baseline = ")); Serial.print(hallBaseline);
  Serial.println(F("  (expect ~338 = 1.65V with 49E on 3V3)"));
  if (hallBaseline < 150 || hallBaseline > 550)
    Serial.println(F("# WARNING: Hall baseline unusual - check 49E pin order / magnet too close"));
}

// |hallDelta| -> mm by linear interpolation in the calibration table
float hallToMm(int d) {
  d = abs(d);
  if (d <= HALL_CAL_DELTA[0]) return HALL_CAL_MM[0];
  for (int i = 1; i < HALL_CAL_N; i++) {
    if (d <= HALL_CAL_DELTA[i]) {
      float f = (float)(d - HALL_CAL_DELTA[i-1]) / (HALL_CAL_DELTA[i] - HALL_CAL_DELTA[i-1]);
      return HALL_CAL_MM[i-1] + f * (HALL_CAL_MM[i] - HALL_CAL_MM[i-1]);
    }
  }
  return HALL_CAL_MM[HALL_CAL_N - 1];
}

void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  if (s.length() == 0) return;

  // QuadStretcher format: t<N>p<DDD>
  int p = s.indexOf('p');
  if (s.charAt(0) == 't' && p > 1) {
    int tactor = s.substring(1, p).toInt();
    int val    = s.substring(p + 1).toInt();
    fsrMode = false;
    if (val >= 200) { servo.detach(); Serial.println(F("# servo detached")); }
    else if (tactor == 0 || tactor == 1) setAngle(val);   // this board drives tactor 1
    return;
  }
  if (s == "m") {
    fsrMode = !fsrMode;
    if (!fsrMode) setAngle(NEUTRAL);
    Serial.println(fsrMode ? F("# FSR mode ON") : F("# FSR mode OFF"));
  } else if (s == "t") {
    tareFsr();
  } else if (s == "h") {
    tareHall();
  } else {
    Serial.println(F("# commands: t1p120 | t0p090 | t0p200 | m | t | h"));
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  pinMode(PIN_FSR_PWR, OUTPUT);
  digitalWrite(PIN_FSR_PWR, HIGH);
  setAngle(NEUTRAL);
  delay(500);                 // let the servo reach neutral
  tareFsr();                  // keep the FSR untouched at power-up
  tareHall();                 // keep the magnet far from the 49E at power-up
  Serial.println(F("# ms,fsrRaw,fsrDelta,angle,hallRaw,hallDelta,disp_mm   (FSR mode ON)"));
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (now - lastSample < 50) return;
  lastSample = now;

  int raw = analogRead(PIN_FSR);
  fsrFilt += SMOOTH * (raw - fsrFilt);
  int delta = (int)fsrFilt - fsrBaseline;

  if (fsrMode) {
    float mag = 0;                                   // 0..1, like Unity's magnitude
    if (delta > FSR_DEADBAND)
      mag = constrain((float)(delta - FSR_DEADBAND) / (FSR_FULL - FSR_DEADBAND), 0.0, 1.0);
    setAngle(NEUTRAL + STRETCH_SIGN * (int)(mag * (ANGLE_MAX - NEUTRAL)));
  }

  Serial.print(now);   Serial.print(',');
  Serial.print(raw);   Serial.print(',');
  int hallRaw = analogRead(PIN_HALL);
  hallFilt += SMOOTH * (hallRaw - hallFilt);
  int hallDelta = (int)hallFilt - hallBaseline;   // sign = which magnet pole faces the sensor

  Serial.print(delta); Serial.print(',');
  Serial.print(angle); Serial.print(',');
  Serial.print(hallRaw);   Serial.print(',');
  Serial.print(hallDelta); Serial.print(',');
  Serial.println(hallToMm(hallDelta), 2);
}
