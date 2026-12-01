/*
  fsr_motor_test.ino
  Initial bench test for:
    - FSR-400 thin-film force sensor (3 g - 500 g)  -> A0 via voltage divider
    - N20 6V 500 RPM gear motor with Hall encoder   -> DRV8833 channel A
    - Encoder A/B                                   -> D2 / D3 (hardware interrupts)
  Board: Elegoo UNO R3 / Arduino Nano / Arduino Nano Every

  ---------------------------------------------------------------------------
  WIRING
  ---------------------------------------------------------------------------
  FSR (voltage divider, FSR on the high side):
      5V ---- FSR ---- A0 ---- 10k resistor ---- GND
      (Use 22k-47k instead of 10k if you mostly care about the light 3-100 g range.)

  DRV8833 board:
      VM   -> + of motor supply (6V: 4xAA pack or bench supply, 2.7-10.8V allowed)
      GND  -> motor supply GND  AND  Arduino GND  (common ground is required!)
      AIN1 -> D9  (PWM)
      AIN2 -> D10 (PWM)
      EEP / SLP / STBY -> D8 (driven HIGH to enable) - or tie to 5V
      AO1  -> motor M1 (power wire, usually red)
      AO2  -> motor M2 (power wire, usually white/black)
      (Do NOT power the motor from the Arduino 5V pin.)

  N20 encoder cable (6 wires; colours vary by seller - check the label/PCB):
      M1, M2   -> AO1, AO2 on DRV8833 (above)
      VCC      -> Arduino 5V
      GND      -> Arduino GND
      C1 / A   -> D2
      C2 / B   -> D3

  ---------------------------------------------------------------------------
  SERIAL COMMANDS  (Serial Monitor @ 115200, line ending "Newline")
  ---------------------------------------------------------------------------
      f <0-255>   run forward at PWM duty      e.g.  f 120
      r <0-255>   run reverse at PWM duty      e.g.  r 200
      s           stop (brake)
      c           coast (outputs off)
      m           toggle FORCE mode: motor speed follows FSR pressure
      z           zero the encoder count
      t           re-tare the FSR (take a new no-load baseline)
      p           pause / resume data streaming
      h           help

  Data line (CSV, every SAMPLE_MS):
      ms, fsrRaw, fsrVolts, fsrOhms, forceEst_g, encCount, outShaftRPM, pwm
*/

// ----------------------------- pins ----------------------------------------
const uint8_t PIN_FSR   = A0;
const uint8_t PIN_AIN1  = 9;
const uint8_t PIN_AIN2  = 10;
const uint8_t PIN_SLEEP = 8;
const uint8_t PIN_ENC_A = 2;   // INT0
const uint8_t PIN_ENC_B = 3;   // INT1

// ----------------------------- settings ------------------------------------
const float    VCC          = 5.0;     // Arduino supply (measure yours for accuracy)
const float    R_FIXED      = 10000.0; // divider resistor in ohms
const uint16_t SAMPLE_MS    = 50;      // 20 Hz data rate

// Encoder: N20 Hall encoders are usually 7 pulses/rev on the motor shaft.
// A 6V 500 RPM N20 is typically a ~1:30 gearbox - CHECK YOUR LISTING.
// Verify: zero ('z'), turn the output shaft exactly 1 turn by hand, read encCount.
const float    ENC_PPR      = 7.0;     // pulses per motor rev, per channel
const float    GEAR_RATIO   = 30.0;
const float    COUNTS_PER_OUTPUT_REV = ENC_PPR * 4.0 * GEAR_RATIO; // x4 quadrature

// Rough force estimate (FSR conductance is ~proportional to force).
// THIS IS UNCALIBRATED. Put known weights on the sensor, log fsrOhms, and fit
// force_g = K / R (or a lookup table). Then update FORCE_K below.
const float    FORCE_K      = 1.0e6;   // grams * ohms (placeholder)

// Force-mode mapping
const int      FSR_DEADBAND = 15;      // ADC counts above baseline before motor starts
const int      FSR_FULL     = 800;     // ADC reading that gives full speed
const uint8_t  PWM_MIN_MOVE = 60;      // N20s often won't spin below ~50-70 PWM

// ----------------------------- state ---------------------------------------
volatile long encCount = 0;
volatile uint8_t encPrev = 0;

int      pwmCmd     = 0;     // -255..255, sign = direction
bool     forceMode  = true;   // starts ON: motor spins only while FSR is pressed
bool     streaming  = true;
int      fsrBaseline = 0;
long     lastCount  = 0;
unsigned long lastSample = 0;

// Quadrature lookup: index = (prev<<2)|curr, value = -1/0/+1
const int8_t QDEC[16] = { 0,-1, 1, 0,  1, 0, 0,-1,  -1, 0, 0, 1,  0, 1,-1, 0 };

// Portable read of A/B (works on UNO, Nano and Nano Every)
inline uint8_t readEncAB() {
  return (digitalRead(PIN_ENC_B) ? 2 : 0) | (digitalRead(PIN_ENC_A) ? 1 : 0);
}

void encoderISR() {
  uint8_t curr = readEncAB();
  encCount += QDEC[(encPrev << 2) | curr];
  encPrev = curr;
}

// ----------------------------- motor ---------------------------------------
// DRV8833: IN1=PWM, IN2=0 -> forward (fast decay); IN1=0, IN2=PWM -> reverse.
void setMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  pwmCmd = pwm;
  if (pwm > 0)      { analogWrite(PIN_AIN2, 0);    analogWrite(PIN_AIN1, pwm);  }
  else if (pwm < 0) { analogWrite(PIN_AIN1, 0);    analogWrite(PIN_AIN2, -pwm); }
  else              { digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH); } // brake
}

void coastMotor() {
  pwmCmd = 0;
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
}

// ----------------------------- FSR -----------------------------------------
int readFsrAvg() {
  long sum = 0;
  for (uint8_t i = 0; i < 8; i++) sum += analogRead(PIN_FSR);
  return sum / 8;
}

void tareFsr() {
  long sum = 0;
  for (uint8_t i = 0; i < 32; i++) { sum += analogRead(PIN_FSR); delay(2); }
  fsrBaseline = sum / 32;
  Serial.print(F("# FSR baseline = ")); Serial.println(fsrBaseline);
}

// ----------------------------- serial --------------------------------------
void printHelp() {
  Serial.println(F("# Commands: f <pwm> | r <pwm> | s | c | m | z | t | p | h"));
  Serial.println(F("# ms,fsrRaw,fsrVolts,fsrOhms,forceEst_g,encCount,rpm,pwm"));
}

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char cmd = tolower(line.charAt(0));
  int val = line.substring(1).toInt();

  switch (cmd) {
    case 'f': forceMode = false; setMotor( abs(val)); break;
    case 'r': forceMode = false; setMotor(-abs(val)); break;
    case 's': forceMode = false; setMotor(0);         break;
    case 'c': forceMode = false; coastMotor();        break;
    case 'm':
      forceMode = !forceMode;
      if (!forceMode) setMotor(0);
      Serial.println(forceMode ? F("# FORCE mode ON") : F("# FORCE mode OFF"));
      break;
    case 'z': noInterrupts(); encCount = 0; interrupts(); lastCount = 0;
              Serial.println(F("# encoder zeroed")); break;
    case 't': tareFsr(); break;
    case 'p': streaming = !streaming; break;
    case 'h': printHelp(); break;
    default:  Serial.println(F("# unknown command, 'h' for help"));
  }
}

// ----------------------------- setup / loop --------------------------------
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_SLEEP, OUTPUT);
  digitalWrite(PIN_SLEEP, HIGH);   // wake the DRV8833
  coastMotor();

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  encPrev = readEncAB();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);

  delay(200);
  Serial.println(F("# FSR + N20/DRV8833 test ready"));
  tareFsr();   // keep the FSR unloaded at power-up
  printHelp();
  lastSample = millis();
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (now - lastSample < SAMPLE_MS) return;
  float dt = (now - lastSample) / 1000.0;
  lastSample = now;

  // --- FSR ---
  int raw = readFsrAvg();
  float volts = raw * VCC / 1023.0;
  float ohms = (volts > 0.01) ? R_FIXED * (VCC - volts) / volts : -1;  // -1 = open (no touch)
  float forceG = (ohms > 0) ? FORCE_K / ohms : 0.0;

  // --- force mode: map pressure to speed ---
  if (forceMode) {
    int delta = raw - fsrBaseline;
    if (delta <= FSR_DEADBAND) setMotor(0);
    else setMotor(map(constrain(delta, FSR_DEADBAND, FSR_FULL),
                      FSR_DEADBAND, FSR_FULL, PWM_MIN_MOVE, 255));
  }

  // --- encoder / speed ---
  noInterrupts(); long count = encCount; interrupts();
  float rpm = ((count - lastCount) / COUNTS_PER_OUTPUT_REV) / dt * 60.0;
  lastCount = count;

  if (streaming) {
    Serial.print(now);        Serial.print(',');
    Serial.print(raw);        Serial.print(',');
    Serial.print(volts, 3);   Serial.print(',');
    Serial.print(ohms, 0);    Serial.print(',');
    Serial.print(forceG, 1);  Serial.print(',');
    Serial.print(count);      Serial.print(',');
    Serial.print(rpm, 1);     Serial.print(',');
    Serial.println(pwmCmd);
  }
}
