/*
  grasp_classifier.ino
  Surgical-grasper stiffness sensing: 2 x FSR-400 (one per jaw) + 49E Hall sensor
  (jaw/handle gap) -> force, deformation, stiffness -> SOFT / MEDIUM / HARD.
  Optional: Grove Servo on D5 gives haptic feedback proportional to grip force.
  Boards: Arduino Uno R3 (incl. LAFVIN/Elegoo clones) or Nano Every.

  ---------------------------------------------------------------------------
  WIRING
    FSR1 : D7 -> FSR1 -> A0 -> 10k -> GND
    FSR2 : D7 -> FSR2 -> A2 -> 10k -> GND      (both FSRs share D7 as power)
    49E  : (flat face toward you) left VCC -> 3V3, middle GND -> GND, right OUT -> A1
    Servo: yellow -> D5, red -> 5V, brown -> GND  (optional, USE_SERVO)

  ---------------------------------------------------------------------------
  HOW IT WORKS
    gap_mm   : Hall reading -> distance, via YOUR caliper calibration table
    F1, F2   : FSR conductance -> newtons, via YOUR known-weight calibration
    Fgrip    : (F1 + F2) / 2  (each jaw pushes with the grip force)
    P_kPa    : Fgrip / FSR active area (5.6 mm dia = 24.6 mm^2)
    Grasp    : contact starts when Fgrip > F_CONTACT -> gap at contact = d0
               deformation = d0 - gap   (how much the object got squeezed)
               stiffness k = slope of force vs deformation (N/mm), least squares
               on release -> classify:  low k = SOFT, mid = MEDIUM, high = HARD
               (same force, more deformation -> softer)

  ---------------------------------------------------------------------------
  SERIAL COMMANDS (115200 baud, Newline). Calibration is saved in EEPROM.
    hcal <mm>          record Hall reading at caliper-measured gap <mm>
    fcal <1|2> <grams> record FSR1/FSR2 reading with known weight on it (0 = no load ok)
    learn <soft|medium|hard>   label the LAST grasp as this class (training)
    show               print all calibration + class thresholds
    clear <hall|fsr1|fsr2|class|all>
    stream             toggle the 50 Hz data stream on/off
    help
*/

#include <EEPROM.h>
#include <Servo.h>
#include <math.h>

// ----------------------------- pins ----------------------------------------
const uint8_t PIN_FSR1    = A0;
const uint8_t PIN_HALL    = A1;
const uint8_t PIN_FSR2    = A2;
const uint8_t PIN_FSR_PWR = 7;
const uint8_t PIN_SERVO   = 5;
const bool    USE_SERVO   = true;

// ----------------------------- constants -----------------------------------
const float R_FIXED       = 10000.0;  // FSR divider resistor (ohm)
const float FSR_AREA_MM2  = 24.63;    // FSR-400 active area, 5.6 mm diameter
const float JAW_RATIO     = 1.0;      // jaw gap / measured gap. 1.0 if you calibrate
                                      // with calipers directly on the JAWS (recommended)
const float F_CONTACT     = 0.15;     // N  grip force that counts as "touching object"
const float F_RELEASE     = 0.08;     // N  below this the grasp is over (hysteresis)
const float F_MIN_EVAL    = 0.5;      // N  grasp must reach this to be classified
const float DEFORM_MIN    = 0.05;     // mm below this = "no measurable deformation"
const float SERVO_F_FULL  = 5.0;      // N  grip force that gives full servo travel
const uint16_t SAMPLE_MS  = 20;       // 50 Hz
const float ALPHA         = 0.35;     // smoothing (0..1, lower = smoother)

// Default class thresholds (N/mm) until you train with 'learn'. PLACEHOLDERS.
const float DEFAULT_K_SOFT_MED = 0.5;
const float DEFAULT_K_MED_HARD = 3.0;

// ----------------------------- calibration storage -------------------------
#define MAX_HALL_PTS 12
#define MAX_FSR_PTS  8
#define CAL_MAGIC    0xCA1B

struct CalPt { float x; float y; };
struct Calib {
  uint16_t magic;
  uint8_t  nHall;
  CalPt    hall[MAX_HALL_PTS];        // x = hall raw ADC, y = gap mm
  uint8_t  nF[2];
  CalPt    fsr[2][MAX_FSR_PTS];       // x = conductance uS, y = force N
  float    logKSum[3];                // learned stiffness per class (sum of ln k)
  uint8_t  kN[3];
} cal;

const char* CLASS_NAME[3] = { "SOFT", "MEDIUM", "HARD" };

// ----------------------------- state ---------------------------------------
Servo servo;
bool  streaming = true;
float hallF = 0, g1F = 0, g2F = 0;    // filtered hall raw / conductances
unsigned long lastSample = 0;

bool  inContact = false;
float d0 = 0, Fmax = 0, dMax = 0;
float sN = 0, sX = 0, sY = 0, sXX = 0, sXY = 0;
float lastK = NAN;                    // stiffness of the last finished grasp

// ----------------------------- helpers -------------------------------------
void saveCal() { EEPROM.put(0, cal); }

void loadCal() {
  EEPROM.get(0, cal);
  if (cal.magic != CAL_MAGIC || cal.nHall > MAX_HALL_PTS ||
      cal.nF[0] > MAX_FSR_PTS || cal.nF[1] > MAX_FSR_PTS) {
    memset(&cal, 0, sizeof(cal));
    cal.magic = CAL_MAGIC;
    saveCal();
    Serial.println(F("# no saved calibration - starting fresh"));
  }
}

float readAvg(uint8_t pin, uint8_t n) {
  long s = 0;
  for (uint8_t i = 0; i < n; i++) s += analogRead(pin);
  return (float)s / n;
}

// FSR conductance in microsiemens (ratiometric: D7 powers the divider)
float conductance_uS(float raw) {
  if (raw < 1) return 0;
  if (raw > 1022) raw = 1022;
  float rFsr = R_FIXED * (1023.0 - raw) / raw;
  return 1.0e6 / rFsr;
}

// insert (x,y) keeping x ascending; replaces a point with (nearly) the same x
bool insertPt(CalPt* a, uint8_t& n, uint8_t maxN, float x, float y) {
  for (uint8_t i = 0; i < n; i++)
    if (fabs(a[i].x - x) < 0.5) { a[i].y = y; return true; }
  if (n >= maxN) return false;
  uint8_t i = n;
  while (i > 0 && a[i - 1].x > x) { a[i] = a[i - 1]; i--; }
  a[i].x = x; a[i].y = y; n++;
  return true;
}

// piecewise-linear interpolation. clampEnds: hold end values outside the table
// (Hall). Otherwise use (0,0) as the implicit first point and extrapolate the
// last segment (FSR: zero conductance = zero force).
float interp(const CalPt* a, uint8_t n, float x, bool clampEnds) {
  if (n == 0) return NAN;
  if (clampEnds) {
    if (n == 1) return a[0].y;
    if (x <= a[0].x) return a[0].y;
    if (x >= a[n - 1].x) return a[n - 1].y;
  } else {
    if (x <= 0) return 0;
    if (x <= a[0].x) return (a[0].x > 0) ? a[0].y * x / a[0].x : a[0].y;
    if (n == 1) return a[0].y * x / a[0].x;
    if (x >= a[n - 1].x) {
      float s = (a[n-1].y - a[n-2].y) / (a[n-1].x - a[n-2].x);
      return a[n-1].y + s * (x - a[n-1].x);
    }
  }
  for (uint8_t i = 1; i < n; i++) {
    if (x <= a[i].x) {
      float f = (x - a[i-1].x) / (a[i].x - a[i-1].x);
      return a[i-1].y + f * (a[i].y - a[i-1].y);
    }
  }
  return a[n - 1].y;
}

// FSR force. Without calibration a rough FSR-400 estimate (~100 uS per N) is used.
float fsrForce(uint8_t idx, float g_uS) {
  if (cal.nF[idx] == 0) return g_uS / 100.0;
  float f = interp(cal.fsr[idx], cal.nF[idx], g_uS, false);
  return f < 0 ? 0 : f;
}

float hallGap(float raw) {
  if (cal.nHall < 2) return NAN;
  return interp(cal.hall, cal.nHall, raw, true) * JAW_RATIO;
}

void thresholds(float& t1, float& t2, bool& learned) {
  learned = cal.kN[0] && cal.kN[1] && cal.kN[2];
  if (!learned) { t1 = DEFAULT_K_SOFT_MED; t2 = DEFAULT_K_MED_HARD; return; }
  float m0 = cal.logKSum[0] / cal.kN[0];
  float m1 = cal.logKSum[1] / cal.kN[1];
  float m2 = cal.logKSum[2] / cal.kN[2];
  t1 = exp((m0 + m1) / 2);   // geometric midpoints (stiffness spans decades)
  t2 = exp((m1 + m2) / 2);
}

uint8_t classify(float k) {
  float t1, t2; bool l;
  thresholds(t1, t2, l);
  if (isinf(k) || k >= t2) return 2;
  if (k >= t1) return 1;
  return 0;
}

// ----------------------------- grasp logic ---------------------------------
void startGrasp(float gap) {
  inContact = true;
  d0 = gap; Fmax = 0; dMax = 0;
  sN = sX = sY = sXX = sXY = 0;
}

void updateGrasp(float gap, float F) {
  float d = d0 - gap;                       // + when jaws close further
  if (d > dMax) dMax = d;
  if (F > Fmax) Fmax = F;
  if (d > -0.5) { sN++; sX += d; sY += F; sXX += d * d; sXY += d * F; }
}

void finishGrasp() {
  inContact = false;
  if (isnan(d0)) { Serial.println(F("# GRASP ignored: Hall not calibrated (need 2+ hcal points)")); return; }
  if (Fmax < F_MIN_EVAL || sN < 5) {
    Serial.print(F("# GRASP too light to classify (Fmax=")); Serial.print(Fmax, 2);
    Serial.println(F(" N) - squeeze harder"));
    return;
  }
  float k;
  if (dMax < DEFORM_MIN) {
    k = INFINITY;                           // no measurable deformation
  } else {
    float den = sN * sXX - sX * sX;
    k = (fabs(den) > 1e-6) ? (sN * sXY - sX * sY) / den : Fmax / dMax;
    if (!(k > 0)) k = Fmax / dMax;
  }
  lastK = k;
  uint8_t c = classify(k);

  Serial.print(F("# GRASP d0="));          Serial.print(d0, 2);
  Serial.print(F("mm deform="));           Serial.print(dMax, 2);
  Serial.print(F("mm Fmax="));             Serial.print(Fmax, 2);
  Serial.print(F("N Pmax="));              Serial.print(Fmax / FSR_AREA_MM2 * 1000.0, 1);
  Serial.print(F("kPa k="));               if (isinf(k)) Serial.print(F("inf")); else Serial.print(k, 3);
  Serial.print(F("N/mm compliance="));     Serial.print(Fmax > 0 ? dMax / Fmax : 0, 3);
  Serial.print(F("mm/N -> "));             Serial.println(CLASS_NAME[c]);
  Serial.println(F("#   (to train: learn soft | learn medium | learn hard)"));
}

// ----------------------------- commands ------------------------------------
void printHelp() {
  Serial.println(F("# hcal <mm> | fcal <1|2> <grams> | learn <soft|medium|hard> | show | clear <hall|fsr1|fsr2|class|all> | stream | help"));
  Serial.println(F("# ms,hallRaw,gap_mm,G1_uS,G2_uS,F1_N,F2_N,Fgrip_N,P_kPa,deform_mm,contact"));
}

void showCal() {
  Serial.print(F("# HALL points (raw -> mm): ")); Serial.println(cal.nHall);
  for (uint8_t i = 0; i < cal.nHall; i++) {
    Serial.print(F("#   ")); Serial.print(cal.hall[i].x, 0);
    Serial.print(F(" -> ")); Serial.println(cal.hall[i].y, 2);
  }
  for (uint8_t f = 0; f < 2; f++) {
    Serial.print(F("# FSR")); Serial.print(f + 1);
    Serial.print(F(" points (uS -> N): ")); Serial.println(cal.nF[f]);
    for (uint8_t i = 0; i < cal.nF[f]; i++) {
      Serial.print(F("#   ")); Serial.print(cal.fsr[f][i].x, 1);
      Serial.print(F(" -> ")); Serial.println(cal.fsr[f][i].y, 3);
    }
  }
  float t1, t2; bool learned;
  thresholds(t1, t2, learned);
  for (uint8_t c = 0; c < 3; c++) {
    Serial.print(F("# ")); Serial.print(CLASS_NAME[c]); Serial.print(F(": "));
    Serial.print(cal.kN[c]); Serial.print(F(" samples"));
    if (cal.kN[c]) { Serial.print(F(", mean k=")); Serial.print(exp(cal.logKSum[c] / cal.kN[c]), 3); Serial.print(F(" N/mm")); }
    Serial.println();
  }
  Serial.print(learned ? F("# thresholds (learned): ") : F("# thresholds (DEFAULT placeholders): "));
  Serial.print(F("SOFT < ")); Serial.print(t1, 3);
  Serial.print(F(" <= MEDIUM < ")); Serial.print(t2, 3);
  Serial.println(F(" <= HARD  [N/mm]"));
}

void checkHallMonotonic() {
  if (cal.nHall < 3) return;
  bool up = cal.hall[1].y > cal.hall[0].y;
  for (uint8_t i = 2; i < cal.nHall; i++)
    if ((cal.hall[i].y > cal.hall[i-1].y) != up) {
      Serial.println(F("# WARNING: Hall table not monotonic - a point may be wrong, or the magnet"));
      Serial.println(F("#          flipped/shifted. Re-measure or 'clear hall' and redo."));
      return;
    }
}

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim(); line.toLowerCase();
  if (line.length() == 0) return;
  int sp = line.indexOf(' ');
  String cmd  = sp < 0 ? line : line.substring(0, sp);
  String rest = sp < 0 ? ""   : line.substring(sp + 1);
  rest.trim();

  if (cmd == "hcal") {
    float mm = rest.toFloat();
    if (rest.length() == 0 || mm < 0) { Serial.println(F("# usage: hcal 12.5")); return; }
    float raw = readAvg(PIN_HALL, 64);
    if (insertPt(cal.hall, cal.nHall, MAX_HALL_PTS, raw, mm)) {
      saveCal();
      Serial.print(F("# HALL cal: raw ")); Serial.print(raw, 1);
      Serial.print(F(" = ")); Serial.print(mm, 2); Serial.print(F(" mm  ("));
      Serial.print(cal.nHall); Serial.println(F(" points)"));
      checkHallMonotonic();
    } else Serial.println(F("# HALL table full - 'clear hall' first"));

  } else if (cmd == "fcal") {
    int idx = rest.toInt();
    int sp2 = rest.indexOf(' ');
    if ((idx != 1 && idx != 2) || sp2 < 0) { Serial.println(F("# usage: fcal 1 100   (FSR1, 100 g)")); return; }
    float grams = rest.substring(sp2 + 1).toFloat();
    float g = conductance_uS(readAvg(idx == 1 ? PIN_FSR1 : PIN_FSR2, 64));
    float N = grams * 0.00980665;
    if (grams == 0) { Serial.print(F("# no-load conductance = ")); Serial.print(g, 1); Serial.println(F(" uS (should be ~0)")); return; }
    if (g < 0.5) { Serial.println(F("# FSR reads ~0 under load - check wiring/placement")); return; }
    if (insertPt(cal.fsr[idx - 1], cal.nF[idx - 1], MAX_FSR_PTS, g, N)) {
      saveCal();
      Serial.print(F("# FSR")); Serial.print(idx); Serial.print(F(" cal: "));
      Serial.print(g, 1); Serial.print(F(" uS = ")); Serial.print(grams, 1);
      Serial.print(F(" g = ")); Serial.print(N, 3); Serial.println(F(" N"));
    } else Serial.println(F("# FSR table full - 'clear fsr1/fsr2' first"));

  } else if (cmd == "learn") {
    int c = rest.startsWith("s") ? 0 : rest.startsWith("m") ? 1 : rest.startsWith("h") ? 2 : -1;
    if (c < 0) { Serial.println(F("# usage: learn soft | learn medium | learn hard")); return; }
    if (isnan(lastK)) { Serial.println(F("# no classified grasp yet - squeeze an object first")); return; }
    float k = isinf(lastK) ? 1000.0 : lastK;   // cap 'no deformation' at 1000 N/mm
    cal.logKSum[c] += log(k); cal.kN[c]++;
    saveCal();
    Serial.print(F("# learned ")); Serial.print(CLASS_NAME[c]);
    Serial.print(F(" sample k=")); Serial.print(k, 3); Serial.println(F(" N/mm"));
    showCal();

  } else if (cmd == "show") {
    showCal();
  } else if (cmd == "clear") {
    if (rest == "hall" || rest == "all") cal.nHall = 0;
    if (rest == "fsr1" || rest == "all") cal.nF[0] = 0;
    if (rest == "fsr2" || rest == "all") cal.nF[1] = 0;
    if (rest == "class" || rest == "all") { for (uint8_t i = 0; i < 3; i++) { cal.logKSum[i] = 0; cal.kN[i] = 0; } }
    saveCal();
    Serial.print(F("# cleared ")); Serial.println(rest);
  } else if (cmd == "stream") {
    streaming = !streaming;
  } else {
    printHelp();
  }
}

// ----------------------------- setup / loop --------------------------------
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  pinMode(PIN_FSR_PWR, OUTPUT);
  digitalWrite(PIN_FSR_PWR, HIGH);
  if (USE_SERVO) { servo.attach(PIN_SERVO); servo.write(90); }
  delay(300);
  loadCal();
  hallF = readAvg(PIN_HALL, 32);
  g1F = conductance_uS(readAvg(PIN_FSR1, 32));
  g2F = conductance_uS(readAvg(PIN_FSR2, 32));
  Serial.println(F("# grasp_classifier ready"));
  showCal();
  printHelp();
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;

  // --- read + smooth ---
  hallF += ALPHA * (readAvg(PIN_HALL, 4) - hallF);
  g1F   += ALPHA * (conductance_uS(readAvg(PIN_FSR1, 4)) - g1F);
  g2F   += ALPHA * (conductance_uS(readAvg(PIN_FSR2, 4)) - g2F);

  float gap   = hallGap(hallF);
  float F1    = fsrForce(0, g1F);
  float F2    = fsrForce(1, g2F);
  float Fgrip = (F1 + F2) / 2.0;
  float P_kPa = Fgrip / FSR_AREA_MM2 * 1000.0;

  // --- grasp state machine ---
  if (!inContact && Fgrip > F_CONTACT)      startGrasp(gap);
  else if (inContact && Fgrip < F_RELEASE)  finishGrasp();
  if (inContact) updateGrasp(gap, Fgrip);
  float deform = (inContact && !isnan(gap)) ? d0 - gap : 0;

  // --- haptic feedback ---
  if (USE_SERVO) servo.write(90 + (int)(constrain(Fgrip / SERVO_F_FULL, 0.0, 1.0) * 70));

  if (streaming) {
    Serial.print(now);          Serial.print(',');
    Serial.print(hallF, 0);     Serial.print(',');
    Serial.print(gap, 2);       Serial.print(',');
    Serial.print(g1F, 1);       Serial.print(',');
    Serial.print(g2F, 1);       Serial.print(',');
    Serial.print(F1, 3);        Serial.print(',');
    Serial.print(F2, 3);        Serial.print(',');
    Serial.print(Fgrip, 3);     Serial.print(',');
    Serial.print(P_kPa, 1);     Serial.print(',');
    Serial.print(deform, 2);    Serial.print(',');
    Serial.println(inContact ? 1 : 0);
  }
}
