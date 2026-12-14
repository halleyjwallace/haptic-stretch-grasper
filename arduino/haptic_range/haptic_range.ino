/*
  haptic_range.ino  -  skin-stretch haptics driven by real FSR / flex sensor data

  Based on the QuadStretcher stretch law (Kim et al., CHI 2024, StretcherManager.AllTactorStretch):
      magnitude = clamp((x - min) / (max - min), 0, 1)        <- their GripMagnitude()
      servo deg = 90 + gain * magnitude * 70,  clamped 20..160  <- their AllTactorStretch()
  In QuadStretcher, x comes from VR hand tracking (always clean). Here x comes from FSRs / a
  flex sensor, so we add what real hardware needs: rest/max calibration per session, an
  oversampled + smoothed reading, a deadband at rest, and a slew limit so noise cannot make
  the tactor jitter.

  WIRING (Uno R3)
    FSR 1 : 5V -> FSR  -> A0 , 22k A0 -> GND
    FSR 2 : 5V -> FSR  -> A2 , 22k A2 -> GND
    Flex  : 5V -> flex -> A1 , 22k A1 -> GND
    Servo 1 : signal -> D5, red -> 5V, brown -> GND     (board LED D13 = stretching)
    Servo 2 : signal -> D6  - moves OPPOSITE to servo 1 (QuadStretcher counteracting tactor pair)
    Board: Uno, Nano or Nano Every

  MODES
    mode prop    continuous stretch, like QuadStretcher (default)
    mode bands   force ranges -> fixed angles:  band N LO HI DEG  /  band N off
    mode onoff   FSR voltage above "von" -> servos go to ON angle and stay while pressed;
                 back below "voff" -> neutral (90). Works WITHOUT rest/max calibration.
                 von 1.0 | voff 0.3 | angle 160
                 fgate 1  -> ALSO require the flex sensor to show the grasper closed:
                 fxon 0.93 | fxoff 0.96  (volts; closing direction is worked out from the order)
    mode off     haptics OFF: servos stay at 90, sensors still stream (baseline test)
    mode stiff   COMPLIANCE haptics. The FSR only says "touching". The size of the stretch comes
                 from the flex sensor: dR% = change in flex RESISTANCE while touching.
                   dR% <= href (hard object) -> hdeg degrees;  dR% >= sref (soft) -> sdeg degrees
                 base touch | base open  : measure dR% from first touch, or from fopen (jaws open)
                 href 2 | sref 8 (percent) | hdeg 5 | sdeg 30 | touch 0.15 (V) | slew 120 (deg/s)
    cal R0 M0 R1 M1 R2 M2      set rest/max raw ADC directly (flex, fsr1, fsr2) - used by the MATLAB app

  COMMANDS  (115200 baud, newline)
    rest | max                 calibrate: hands off  /  squeeze hard 2-3x in 4 s
    src force | src bend       input: FSR force (default) or flex bend
    need any|both|1|2          any = stronger FSR, both = weaker FSR, or a single FSR
    gain 1.0                   -1..1 : direction and size of stretch (1 -> 90..160, -1 -> 90..20)
    dead 5                     % ignored at rest (stops noise twitching the tactor)
    smooth 0.3                 0..1 : lower = smoother but slower
    mirror 1 | mirror 0        servo 2 opposite to servo 1 (default) / same as servo 1
    t1p120 | t2p060 | t0p090   QuadStretcher manual commands (t0 = both); t0p200 = relax
    auto                       leave manual mode
    show | cfg | stream | reset

  DATA (25 Hz):  ms,bend%,fsr1%,fsr2%,used%,band,angle,flexV,fsr1V,fsr2V,dR%   ("raw 1" adds unfiltered flexV,fsr1V,fsr2V)
*/

#include <Servo.h>
#include <EEPROM.h>

const uint8_t PIN_FLEX = A1, PIN_FSR1 = A0, PIN_FSR2 = A2, PIN_SERVO = 5, PIN_SERVO2 = 6, PIN_LED = 13;
const int NEUTRAL = 90, DEG_RANGE = 70;          // QuadStretcher: 90 +/- 70
const uint8_t NB = 5;
const float HYST = 3.0;                           // % margin before leaving a band
const uint16_t MAGIC = 0x4A59;

struct Settings {
  uint16_t magic;
  float rest[3], maxv[3];                         // flex, fsr1, fsr2 raw ADC
  float lo[NB], hi[NB];
  uint8_t ang[NB];
  uint8_t need;                                   // 0 any, 1 both, 2 fsr1, 3 fsr2
  uint8_t mode;                                   // 0 prop, 1 bands
  uint8_t src;                                    // 0 force, 1 bend
  float gain, dead, smooth;
  uint8_t mirror;                                 // 1: servo 2 = 180 - servo 1
  float von, voff;                                // on/off mode thresholds, volts
  uint8_t onAngle;
  uint8_t fgate;                                  // 1: flex must also show "closed"
  float fxon, fxoff;                              // flex thresholds, volts
  float href, sref;                               // compliance mode: flex resistance change (%) hard / soft
  uint8_t hdeg, sdeg;                             // compliance mode: stretch (deg from 90) hard / soft
  float slew, touch, fopen;                       // servo speed deg/s; FSR touch level V; flex V with jaws open
  uint8_t base;                                   // 0 = measure from touch, 1 = from fopen
};
Settings S;

Servo servo, servo2;
bool streaming = true, manual = false, rawOn = false;   // rawOn: also send unfiltered volts
bool contact = false;                             // FSR says something is touched
float r0 = 1, dR = 0, peakR = 0;                  // flex resistance reference, change %, peak in this grasp
float angleF = NEUTRAL;                           // smoothed command
int angle = NEUTRAL;
int8_t band = -1;
float filt[3];

// ------------------------------------------------------------------ sensing
float readAvg(uint8_t pin) {
  analogRead(pin);                                // settle the ADC after switching channel
  long s = 0;
  for (uint8_t i = 0; i < 16; i++) s += analogRead(pin);
  return s / 16.0;
}
void readAll(float v[3]) { v[0] = readAvg(PIN_FLEX); v[1] = readAvg(PIN_FSR1); v[2] = readAvg(PIN_FSR2); }

bool calibrated(uint8_t i) { return fabs(S.maxv[i] - S.rest[i]) >= 3; }

float pct(uint8_t i, float raw) {                 // QuadStretcher GripMagnitude(), in %
  if (!calibrated(i)) return 0;
  return constrain((raw - S.rest[i]) / (S.maxv[i] - S.rest[i]) * 100.0, 0.0, 100.0);
}

// ------------------------------------------------------------------ settings
void defaults() {
  S.magic = MAGIC;
  for (uint8_t i = 0; i < 3; i++) { S.rest[i] = 0; S.maxv[i] = 0; }
  for (uint8_t b = 0; b < NB; b++) { S.lo[b] = 0; S.hi[b] = 0; S.ang[b] = 0; }
  S.lo[0] = 10; S.hi[0] = 35;  S.ang[0] = 110;
  S.lo[1] = 35; S.hi[1] = 65;  S.ang[1] = 130;
  S.lo[2] = 65; S.hi[2] = 100; S.ang[2] = 160;
  S.need = 0; S.mode = 4; S.src = 0;               // default: haptics off
  S.gain = 1.0; S.dead = 5; S.smooth = 0.3; S.mirror = 1;
  S.von = 1.0; S.voff = 0.3; S.onAngle = 160;
  S.fgate = 0; S.fxon = 0.93; S.fxoff = 0.96;
  S.href = 2; S.sref = 8; S.hdeg = 5; S.sdeg = 30;
  S.slew = 120; S.touch = 0.15; S.fopen = 1.0; S.base = 0;
}
void save() { EEPROM.put(0, S); }

void cfgLine() {
  // CFG,need,(lo,hi,ang)x5,calFlex,calF1,calF2,mode,src,gain*100,dead,smooth*100
  Serial.print(F("CFG,")); Serial.print(S.need);
  for (uint8_t b = 0; b < NB; b++) {
    Serial.print(','); Serial.print(S.lo[b], 0); Serial.print(','); Serial.print(S.hi[b], 0);
    Serial.print(','); Serial.print(S.ang[b]);
  }
  for (uint8_t i = 0; i < 3; i++) { Serial.print(','); Serial.print(calibrated(i)); }
  Serial.print(','); Serial.print(S.mode); Serial.print(','); Serial.print(S.src);
  Serial.print(','); Serial.print((int)round(S.gain * 100)); Serial.print(','); Serial.print(S.dead, 0);
  Serial.print(','); Serial.print((int)round(S.smooth * 100));
  Serial.print(','); Serial.print((int)round(S.von * 100));
  Serial.print(','); Serial.print((int)round(S.voff * 100));
  Serial.print(','); Serial.print(S.onAngle);
  Serial.print(','); Serial.print(S.fgate);
  Serial.print(','); Serial.print((int)round(S.fxon * 1000));
  Serial.print(','); Serial.print((int)round(S.fxoff * 1000));
  Serial.print(','); Serial.print((int)round(S.href * 10));
  Serial.print(','); Serial.print((int)round(S.sref * 10));
  Serial.print(','); Serial.print(S.hdeg); Serial.print(','); Serial.print(S.sdeg);
  Serial.print(','); Serial.print((int)S.slew); Serial.print(','); Serial.print((int)round(S.touch * 100));
  Serial.print(','); Serial.print(S.base); Serial.print(','); Serial.println((int)round(S.fopen * 1000));
}

void show() {
  const char* nm[3] = {"flex", "fsr1", "fsr2"};
  Serial.println(F("# ---------- settings ----------"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("#  ")); Serial.print(nm[i]); Serial.print(F(" rest=")); Serial.print(S.rest[i], 1);
    Serial.print(F(" max=")); Serial.print(S.maxv[i], 1);
    if (!calibrated(i)) Serial.print(F("  <-- NOT CALIBRATED"));
    Serial.println();
  }
  Serial.print(F("#  mode=")); Serial.print(S.mode == 4 ? F("off") : S.mode == 3 ? F("stiff") : (S.mode == 2 ? F("onoff") : (S.mode == 1 ? F("bands") : F("prop"))));
  Serial.print(F("  href=")); Serial.print(S.href, 3); Serial.print(F(" sref=")); Serial.print(S.sref, 3);
  Serial.print(F(" hdeg=")); Serial.print(S.hdeg); Serial.print(F(" sdeg=")); Serial.print(S.sdeg);
  Serial.print(F("  von=")); Serial.print(S.von, 2); Serial.print(F("V voff=")); Serial.print(S.voff, 2);
  Serial.print(F("V angle=")); Serial.print(S.onAngle);
  Serial.print(F(" fgate=")); Serial.print(S.fgate); Serial.print(F(" fxon=")); Serial.print(S.fxon, 3);
  Serial.print(F(" fxoff=")); Serial.print(S.fxoff, 3);
  Serial.print(F("  src=")); Serial.print(S.src ? F("bend") : F("force"));
  Serial.print(F("  need=")); Serial.print(S.need);
  Serial.print(F("  gain=")); Serial.print(S.gain, 2);
  Serial.print(F("  dead=")); Serial.print(S.dead, 0);
  Serial.print(F("%  smooth=")); Serial.print(S.smooth, 2);
  Serial.print(F("  mirror=")); Serial.println(S.mirror);
  for (uint8_t b = 0; b < NB; b++) if (S.ang[b]) {
    Serial.print(F("#  band ")); Serial.print(b + 1); Serial.print(F(": ")); Serial.print(S.lo[b], 0);
    Serial.print(F("-")); Serial.print(S.hi[b], 0); Serial.print(F("% -> ")); Serial.println(S.ang[b]);
  }
  Serial.println(F("# ms,bend%,fsr1%,fsr2%,used%,band,angle"));
  cfgLine();
}

// ------------------------------------------------------------------ compliance
float relR(float v) { v = constrain(v, 0.02, 4.98); return (5.0 - v) / v; }   // flex R / divider R

// runs in EVERY mode, so baseline (haptics off) grasps are measured the same way
void updateGrasp(float fsrV, float flexV) {
  if (!contact && fsrV >= S.touch) { contact = true; peakR = 0; r0 = relR(S.base ? S.fopen : flexV); }
  else if (contact && fsrV < S.touch * 0.5) {
    contact = false;
    Serial.print(F("# GRASP peak flex change ")); Serial.print(peakR, 1); Serial.println(F(" %"));
  }
  dR = contact ? fabs(relR(flexV) / r0 - 1) * 100.0 : 0;
  if (dR > peakR) peakR = dR;
}

// soft (large dR) -> sdeg, hard (small dR) -> hdeg
float stretchDeg() {
  if (!contact || S.sref - S.href < 0.1) return 0;
  float m = constrain((dR - S.href) / (S.sref - S.href), 0.0, 1.0);
  return S.hdeg + m * ((float)S.sdeg - S.hdeg);
}

// ------------------------------------------------------------------ servo
void writeServo(float target) {
  target = constrain(target, 20, 160);
  float st = S.slew * 0.02;                       // 20 ms step
  angleF += constrain(target - angleF, -st, st);      // slew limit
  int a = (int)round(angleF);
  if (abs(a - angle) >= 1) {
    if (!servo.attached()) servo.attach(PIN_SERVO);
    if (!servo2.attached()) servo2.attach(PIN_SERVO2);
    servo.write(a);
    servo2.write(S.mirror ? 180 - a : a);
    angle = a;
  }
}

// ------------------------------------------------------------------ calibration
void doRest() {
  Serial.println(F("# REST: grasper open, hands off... (1 s)"));
  float sum[3] = {0, 0, 0};
  for (int n = 0; n < 50; n++) { float v[3]; readAll(v); for (uint8_t i = 0; i < 3; i++) sum[i] += v[i]; delay(20); }
  for (uint8_t i = 0; i < 3; i++) { S.rest[i] = sum[i] / 50; filt[i] = S.rest[i]; }
  save();
  Serial.println(F("# REST saved. Now: max"));
  cfgLine();
}

void doMax() {
  Serial.println(F("# MAX: squeeze HARD 2-3 times now... (4 s)"));
  float ext[3] = {S.rest[0], S.rest[1], S.rest[2]};
  unsigned long t0 = millis();
  while (millis() - t0 < 4000) {
    float v[3]; readAll(v);
    for (uint8_t i = 0; i < 3; i++)
      if (fabs(v[i] - S.rest[i]) > fabs(ext[i] - S.rest[i])) ext[i] = v[i];
    delay(10);
  }
  for (uint8_t i = 0; i < 3; i++) S.maxv[i] = S.rest[i] + 0.9 * (ext[i] - S.rest[i]);
  save();
  Serial.println(F("# MAX saved."));
  show();
}

// ------------------------------------------------------------------ commands
void cmdBand(String arg) {
  int n = arg.toInt();
  if (n < 1 || n > NB) { Serial.println(F("# band 1-5")); return; }
  uint8_t b = n - 1;
  int p1 = arg.indexOf(' ');
  String r = p1 < 0 ? "" : arg.substring(p1 + 1); r.trim();
  if (r == "off") { S.ang[b] = 0; save(); cfgLine(); return; }
  float v[3]; uint8_t k = 0;
  while (r.length() && k < 3) {
    int p = r.indexOf(' ');
    v[k++] = (p < 0 ? r : r.substring(0, p)).toFloat();
    r = p < 0 ? "" : r.substring(p + 1); r.trim();
  }
  if (k < 3 || v[1] <= v[0]) { Serial.println(F("# usage: band 2 35 65 130")); return; }
  S.lo[b] = constrain(v[0], 0, 100); S.hi[b] = constrain(v[1], 0, 100);
  S.ang[b] = constrain((int)v[2], 20, 160);
  save(); cfgLine();
}

void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;

  // QuadStretcher manual protocol: t<N>p<DDD>   (t0p200 = relax / detach)
  int p = s.indexOf('p');
  if (s.charAt(0) == 't' && p > 1 && isDigit(s.charAt(1))) {
    int tactor = s.substring(1, p).toInt();
    int val = s.substring(p + 1).toInt();
    manual = true;
    if (val >= 200) { servo.detach(); servo2.detach(); Serial.println(F("# servos relaxed (send auto to resume)")); return; }
    val = constrain(val, 20, 160);
    if (tactor == 1)      { if (!servo.attached()) servo.attach(PIN_SERVO);   servo.write(val);  angle = val; angleF = val; }
    else if (tactor == 2) { if (!servo2.attached()) servo2.attach(PIN_SERVO2); servo2.write(val); }
    else                  { angleF = val; angle = -1; writeServo(val); }
    return;
  }

  int sp = s.indexOf(' ');
  String cmd = sp < 0 ? s : s.substring(0, sp);
  String arg = sp < 0 ? "" : s.substring(sp + 1); arg.trim();
  float x = arg.toFloat();

  if      (cmd == "rest")   doRest();
  else if (cmd == "max")    doMax();
  else if (cmd == "band")   cmdBand(arg);
  else if (cmd == "mode")   { S.mode = arg == "bands" ? 1 : (arg == "onoff" ? 2 : (arg == "stiff" ? 3 : (arg == "off" ? 4 : 0))); save(); cfgLine(); }
  else if (cmd == "href")   { S.href = constrain(x, 0, 300); save(); cfgLine(); }
  else if (cmd == "sref")   { S.sref = constrain(x, 0, 300); save(); cfgLine(); }
  else if (cmd == "hdeg")   { S.hdeg = constrain((int)x, 0, 70); save(); cfgLine(); }
  else if (cmd == "sdeg")   { S.sdeg = constrain((int)x, 0, 70); save(); cfgLine(); }
  else if (cmd == "slew")   { S.slew = constrain(x, 20, 300); save(); cfgLine(); }
  else if (cmd == "touch")  { S.touch = constrain(x, 0.05, 2); save(); cfgLine(); }
  else if (cmd == "fopen")  { S.fopen = constrain(x, 0.05, 4.95); save(); cfgLine(); }
  else if (cmd == "base")   { S.base = arg == "open" ? 1 : 0; save(); cfgLine(); }
  else if (cmd == "von")    { S.von = constrain(x, 0.05, 4.9); if (S.voff >= S.von) S.voff = S.von / 2; save(); cfgLine(); }
  else if (cmd == "voff")   { S.voff = constrain(x, 0.0, S.von - 0.05); save(); cfgLine(); }
  else if (cmd == "angle")  { S.onAngle = constrain((int)x, 20, 160); save(); cfgLine(); }
  else if (cmd == "fgate")  { S.fgate = x > 0.5; save(); cfgLine(); }
  else if (cmd == "fxon")   { S.fxon = constrain(x, 0, 5); save(); cfgLine(); }
  else if (cmd == "fxoff")  { S.fxoff = constrain(x, 0, 5); save(); cfgLine(); }
  else if (cmd == "cal")    { cmdCal(arg); }
  else if (cmd == "src")    { S.src = arg == "bend" ? 1 : 0; save(); cfgLine(); }
  else if (cmd == "need")   { S.need = arg == "both" ? 1 : (arg == "1" ? 2 : (arg == "2" ? 3 : 0)); save(); cfgLine(); }
  else if (cmd == "gain")   { S.gain = constrain(x, -1, 1); save(); cfgLine(); }
  else if (cmd == "dead")   { S.dead = constrain(x, 0, 50); save(); cfgLine(); }
  else if (cmd == "smooth") { S.smooth = constrain(x, 0.05, 1); save(); cfgLine(); }
  else if (cmd == "mirror") { S.mirror = arg == "0" ? 0 : 1; save(); show(); }
  else if (cmd == "auto")   { manual = false; Serial.println(F("# auto")); }
  else if (cmd == "show")   show();
  else if (cmd == "cfg")    cfgLine();
  else if (cmd == "stream") streaming = !streaming;
  else if (cmd == "raw")    rawOn = x > 0.5;
  else if (cmd == "reset")  { defaults(); save(); show(); }
  else Serial.println(F("# rest|max|mode prop|bands|src force|bend|need any|both|1|2|gain|dead|smooth|band|show"));
}

void cmdCal(String a) {
  float v[6]; uint8_t k = 0;
  a.trim();
  while (a.length() && k < 6) {
    int p = a.indexOf(' ');
    v[k++] = (p < 0 ? a : a.substring(0, p)).toFloat();
    a = p < 0 ? "" : a.substring(p + 1); a.trim();
  }
  if (k < 6) { Serial.println(F("# usage: cal R0 M0 R1 M1 R2 M2")); return; }
  for (uint8_t i = 0; i < 3; i++) { S.rest[i] = v[2*i]; S.maxv[i] = v[2*i + 1]; }
  save(); Serial.println(F("# CAL saved")); cfgLine();
}

int8_t findBand(float v) {
  if (band >= 0 && S.ang[band] && v >= S.lo[band] - HYST && v <= S.hi[band] + HYST) return band;
  for (uint8_t b = 0; b < NB; b++) if (S.ang[b] && v >= S.lo[b] && v <= S.hi[b]) return b;
  return -1;
}

// ------------------------------------------------------------------ main
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  pinMode(PIN_LED, OUTPUT);
  EEPROM.get(0, S);
  if (S.magic != MAGIC) { defaults(); save(); }
  servo.attach(PIN_SERVO); servo.write(NEUTRAL);
  servo2.attach(PIN_SERVO2); servo2.write(NEUTRAL);
  float v[3]; readAll(v); for (uint8_t i = 0; i < 3; i++) filt[i] = v[i];
  Serial.println(F("# haptic_range ready (QuadStretcher-style). rest, then max."));
  show();
}

void loop() {
  handleSerial();
  static unsigned long last = 0;
  static uint8_t tick = 0;
  unsigned long now = millis();
  if (now - last < 20) return;                     // 50 Hz control (servo frame rate)
  last = now;

  float v[3]; readAll(v);
  for (uint8_t i = 0; i < 3; i++) filt[i] += S.smooth * (v[i] - filt[i]);
  float bend = pct(0, filt[0]), f1 = pct(1, filt[1]), f2 = pct(2, filt[2]);
  float volts[3];
  for (uint8_t i = 0; i < 3; i++) volts[i] = filt[i] * 5.0 / 1023.0;

  float force;
  switch (S.need) {
    case 1:  force = min(f1, f2); break;
    case 2:  force = f1; break;
    case 3:  force = f2; break;
    default: force = max(f1, f2);
  }
  float used = S.src ? bend : force;

  float vv;
  switch (S.need) {
    case 1:  vv = min(volts[1], volts[2]); break;
    case 2:  vv = volts[1]; break;
    case 3:  vv = volts[2]; break;
    default: vv = max(volts[1], volts[2]);
  }
  updateGrasp(vv, volts[0]);

  if (!manual) {
    if (S.mode == 0) {
      // QuadStretcher AllTactorStretch with a rest deadband
      float mag = used <= S.dead ? 0 : (used - S.dead) / (100.0 - S.dead);
      band = mag > 0 ? 0 : -1;
      writeServo(NEUTRAL + S.gain * mag * DEG_RANGE);
    } else if (S.mode == 1) {
      band = findBand(used);
      writeServo(band >= 0 ? S.ang[band] : NEUTRAL);
    } else if (S.mode == 2) {
      bool closing = S.fxon < S.fxoff;               // flex voltage falls as the grasper closes
      bool flexClosed = closing ? volts[0] <= S.fxon  : volts[0] >= S.fxon;
      bool flexOpen   = closing ? volts[0] >= S.fxoff : volts[0] <= S.fxoff;
      if (band < 0 && vv >= S.von && (!S.fgate || flexClosed)) band = 0;
      else if (band >= 0 && (vv <= S.voff || (S.fgate && flexOpen))) band = -1;
      writeServo(band >= 0 ? S.onAngle : NEUTRAL);
    } else if (S.mode == 3) {
      band = contact ? 0 : -1;
      writeServo(NEUTRAL + stretchDeg());
    } else {
      band = -1;
      writeServo(NEUTRAL);
    }
  }
  digitalWrite(PIN_LED, abs(angle - NEUTRAL) > 2);

  if (streaming && (++tick & 1)) {                  // 25 Hz data
    Serial.print(now);      Serial.print(',');
    Serial.print(bend, 1);  Serial.print(',');
    Serial.print(f1, 1);    Serial.print(',');
    Serial.print(f2, 1);    Serial.print(',');
    Serial.print(used, 1);  Serial.print(',');
    Serial.print(S.mode == 1 ? band + 1 : (band >= 0 ? 1 : 0)); Serial.print(',');
    Serial.print(angle);      Serial.print(',');
    Serial.print(volts[0], 3); Serial.print(',');
    Serial.print(volts[1], 3); Serial.print(',');
    Serial.print(volts[2], 3); Serial.print(',');
    Serial.print(dR, 2);
    if (rawOn) for (uint8_t i = 0; i < 3; i++) { Serial.print(','); Serial.print(v[i] * 5.0 / 1023.0, 3); }
    Serial.println();
  }
}
