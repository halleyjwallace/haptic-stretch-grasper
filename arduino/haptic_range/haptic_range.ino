/*
  haptic_range.ino  -  FSR force RANGES -> specific servo angles
  Each sensor is scaled 0..100 % between REST and MAX (no exact newtons needed).
  If one or both FSRs fall inside a force band, the servo goes to that band's angle.

  WIRING (Uno R3)
    Flex  : 5V -> flex -> A1 , 22k A1 -> GND   (logged only)
    FSR 1 : 5V -> FSR  -> A0 , 22k A0 -> GND
    FSR 2 : 5V -> FSR  -> A2 , 22k A2 -> GND
    Servo : yellow -> D5, red -> 5V, brown/black -> GND
    Board LED (D13) is on whenever a band is active.

  QUICK START  (Serial Monitor 115200, "Newline")
    rest   grasper open, hands off             -> 0 %
    max    then squeeze HARD 2-3 times in 4 s   -> 100 %
    Default bands (force %  -> servo angle; below band 1 = 90 deg neutral/off):
       band 1:  10 -  35 %  -> 110 deg
       band 2:  35 -  65 %  -> 130 deg
       band 3:  65 - 100 %  -> 160 deg

  COMMANDS
    band 2 35 65 130     set band 2 = 35..65 %  -> 130 deg   (up to 5 bands, 20..160 deg)
    band 2 off           remove band 2
    need any             band chosen by the STRONGER FSR  (one OR both in range)  [default]
    need both            band chosen by the WEAKER FSR    (BOTH must be in range)
    need 1 | need 2      use only FSR 1 or FSR 2
    rest | max | show | cfg | stream | reset | help
    Settings are saved on the board (EEPROM).

  DATA LINE (20 Hz):  ms,bend%,fsr1%,fsr2%,used%,band,angle
*/

#include <Servo.h>
#include <EEPROM.h>

const uint8_t PIN_FLEX = A1, PIN_FSR1 = A0, PIN_FSR2 = A2, PIN_SERVO = 5, PIN_LED = 13;
const int NEUTRAL = 90;
const uint8_t NB = 5;
const float HYST = 3.0;           // % margin before leaving a band (stops flicker at edges)
const uint16_t MAGIC = 0x4A53;    // changed -> old settings are replaced by the new defaults

struct Settings {
  uint16_t magic;
  float rest[3], maxv[3];         // flex, fsr1, fsr2 (raw ADC)
  float lo[NB], hi[NB];           // band limits, %
  uint8_t ang[NB];                // band angle, 0 = band unused
  uint8_t need;                   // 0 any, 1 both, 2 fsr1, 3 fsr2
};
Settings S;

Servo servo;
bool streaming = true;
int angle = NEUTRAL;
int8_t band = -1;                 // active band index, -1 = none
float filt[3];

// ------------------------------------------------------------------ helpers
float readAvg(uint8_t pin) {
  analogRead(pin);
  long s = 0;
  for (uint8_t i = 0; i < 8; i++) s += analogRead(pin);
  return s / 8.0;
}
void readAll(float v[3]) { v[0] = readAvg(PIN_FLEX); v[1] = readAvg(PIN_FSR1); v[2] = readAvg(PIN_FSR2); }

bool calibrated(uint8_t i) { return fabs(S.maxv[i] - S.rest[i]) >= 3; }

float pct(uint8_t i, float raw) {
  if (!calibrated(i)) return 0;
  return constrain((raw - S.rest[i]) / (S.maxv[i] - S.rest[i]) * 100.0, 0.0, 100.0);
}

void defaults() {
  S.magic = MAGIC;
  for (uint8_t i = 0; i < 3; i++) { S.rest[i] = 0; S.maxv[i] = 0; }
  for (uint8_t b = 0; b < NB; b++) { S.lo[b] = 0; S.hi[b] = 0; S.ang[b] = 0; }
  S.lo[0] = 10; S.hi[0] = 35;  S.ang[0] = 110;
  S.lo[1] = 35; S.hi[1] = 65;  S.ang[1] = 130;
  S.lo[2] = 65; S.hi[2] = 100; S.ang[2] = 160;
  S.need = 0;
}
void save() { EEPROM.put(0, S); }

void setAngle(int a) {
  a = constrain(a, 20, 160);
  if (a != angle) { angle = a; servo.write(angle); }
}

const char* needName() {
  switch (S.need) { case 1: return "both (weaker FSR decides)"; case 2: return "FSR 1 only";
                    case 3: return "FSR 2 only"; default: return "any (stronger FSR decides)"; }
}

void cfgLine();

void show() {
  Serial.println(F("# ---------- settings ----------"));
  const char* nm[3] = {"flex", "fsr1", "fsr2"};
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("#  ")); Serial.print(nm[i]);
    Serial.print(F("  rest=")); Serial.print(S.rest[i], 1);
    Serial.print(F("  max="));  Serial.print(S.maxv[i], 1);
    if (!calibrated(i)) Serial.print(F("   <-- NOT CALIBRATED (rest, then max)"));
    Serial.println();
  }
  Serial.print(F("#  need: ")); Serial.println(needName());
  Serial.println(F("#  bands (force % -> servo deg), otherwise 90 deg:"));
  for (uint8_t b = 0; b < NB; b++) {
    if (!S.ang[b]) continue;
    Serial.print(F("#    band ")); Serial.print(b + 1); Serial.print(F(": "));
    Serial.print(S.lo[b], 0); Serial.print(F(" - ")); Serial.print(S.hi[b], 0);
    Serial.print(F(" %  -> ")); Serial.print(S.ang[b]); Serial.println(F(" deg"));
  }
  Serial.println(F("# ms,bend%,fsr1%,fsr2%,used%,band,angle"));
  cfgLine();
}

// machine-readable settings for the MATLAB app:
// CFG,need,lo1,hi1,ang1,...,lo5,hi5,ang5,calFlex,calFsr1,calFsr2
void cfgLine() {
  Serial.print(F("CFG,")); Serial.print(S.need);
  for (uint8_t b = 0; b < NB; b++) {
    Serial.print(','); Serial.print(S.lo[b], 0);
    Serial.print(','); Serial.print(S.hi[b], 0);
    Serial.print(','); Serial.print(S.ang[b]);
  }
  for (uint8_t i = 0; i < 3; i++) { Serial.print(','); Serial.print(calibrated(i)); }
  Serial.println();
}

void help() {
  Serial.println(F("# band N LO HI DEG | band N off | need any|both|1|2"));
  Serial.println(F("# rest | max | show | stream | reset"));
}

// ------------------------------------------------------------------ calibration
void doRest() {
  Serial.println(F("# REST: grasper open, hands off... (1 s)"));
  float sum[3] = {0, 0, 0};
  for (int n = 0; n < 50; n++) { float v[3]; readAll(v); for (uint8_t i = 0; i < 3; i++) sum[i] += v[i]; delay(20); }
  for (uint8_t i = 0; i < 3; i++) S.rest[i] = sum[i] / 50;
  save();
  Serial.println(F("# REST saved. Now type: max"));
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
  // 90 % of the hardest squeeze = 100 %, so a firm (not maximal) squeeze reaches the top band
  for (uint8_t i = 0; i < 3; i++) S.maxv[i] = S.rest[i] + 0.9 * (ext[i] - S.rest[i]);
  save();
  Serial.println(F("# MAX saved."));
  show();
}

// ------------------------------------------------------------------ bands
int8_t findBand(float v) {
  // stay in the current band until v leaves it by more than HYST
  if (band >= 0 && S.ang[band] && v >= S.lo[band] - HYST && v <= S.hi[band] + HYST) return band;
  for (uint8_t b = 0; b < NB; b++)
    if (S.ang[b] && v >= S.lo[b] && v <= S.hi[b]) return b;
  return -1;
}

void cmdBand(String arg) {
  // "N LO HI DEG"  or  "N off"
  int n = arg.toInt();
  if (n < 1 || n > NB) { Serial.println(F("# band number must be 1-5")); return; }
  uint8_t b = n - 1;
  int p1 = arg.indexOf(' ');
  String rest = p1 < 0 ? "" : arg.substring(p1 + 1); rest.trim();
  if (rest == "off") { S.ang[b] = 0; save(); show(); return; }
  float v[3]; uint8_t k = 0;
  while (rest.length() && k < 3) {
    int p = rest.indexOf(' ');
    v[k++] = (p < 0 ? rest : rest.substring(0, p)).toFloat();
    rest = p < 0 ? "" : rest.substring(p + 1); rest.trim();
  }
  if (k < 3 || v[1] <= v[0]) { Serial.println(F("# usage: band 2 35 65 130   (LO < HI)")); return; }
  S.lo[b] = constrain(v[0], 0, 100); S.hi[b] = constrain(v[1], 0, 100);
  S.ang[b] = constrain((int)v[2], 20, 160);
  save(); show();
}

// ------------------------------------------------------------------ commands
void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;
  int sp = s.indexOf(' ');
  String cmd = sp < 0 ? s : s.substring(0, sp);
  String arg = sp < 0 ? "" : s.substring(sp + 1); arg.trim();

  if      (cmd == "rest")   doRest();
  else if (cmd == "max")    doMax();
  else if (cmd == "band")   cmdBand(arg);
  else if (cmd == "need")   { S.need = arg == "both" ? 1 : (arg == "1" ? 2 : (arg == "2" ? 3 : 0)); save(); show(); }
  else if (cmd == "show" || cmd == "bands") show();
  else if (cmd == "cfg")    cfgLine();
  else if (cmd == "stream") streaming = !streaming;
  else if (cmd == "reset")  { defaults(); save(); show(); }
  else help();
}

// ------------------------------------------------------------------ main
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  pinMode(PIN_LED, OUTPUT);
  EEPROM.get(0, S);
  if (S.magic != MAGIC) { defaults(); save(); }
  servo.attach(PIN_SERVO); servo.write(NEUTRAL);
  float v[3]; readAll(v); for (uint8_t i = 0; i < 3; i++) filt[i] = v[i];
  Serial.println(F("# haptic_range (force bands) ready. Type: rest  then  max"));
  show();
}

void loop() {
  handleSerial();
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 50) return;               // 20 Hz
  last = now;

  float v[3]; readAll(v);
  for (uint8_t i = 0; i < 3; i++) filt[i] += 0.5 * (v[i] - filt[i]);
  float bend = pct(0, filt[0]), f1 = pct(1, filt[1]), f2 = pct(2, filt[2]);

  float used;
  switch (S.need) {
    case 1:  used = min(f1, f2); break;      // both must be in range
    case 2:  used = f1; break;
    case 3:  used = f2; break;
    default: used = max(f1, f2);             // one or both in range
  }

  band = findBand(used);
  setAngle(band >= 0 ? S.ang[band] : NEUTRAL);
  digitalWrite(PIN_LED, band >= 0);

  if (streaming) {
    Serial.print(now);      Serial.print(',');
    Serial.print(bend, 1);  Serial.print(',');
    Serial.print(f1, 1);    Serial.print(',');
    Serial.print(f2, 1);    Serial.print(',');
    Serial.print(used, 1);  Serial.print(',');
    Serial.print(band + 1); Serial.print(',');
    Serial.println(angle);
  }
}
