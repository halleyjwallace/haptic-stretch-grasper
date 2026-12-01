/*
  sensor_stream.ino  -  raw data streamer for the MATLAB apps
    BendForceLab   (flex bend vs FSR force, repeatability)
    HallCalibrator (still works: column 2 is A1, column 3 is A0)

  Streams at 100 Hz, raw ADC counts (0..1023), each averaged over 8 reads:
      ms,a1,a0,a2        ->   ms,flex,fsr1,fsr2

  Wiring (Uno R3 / Nano):
    Flex sensor : 5V -> flex -> A1 ,  22k (or 10k/47k) from A1 -> GND
    FSR 1       : D7 -> FSR  -> A0 ,  10k from A0 -> GND
    FSR 2       : D7 -> FSR  -> A2 ,  10k from A2 -> GND
    (A 49E Hall sensor can go on A1 instead of the flex sensor:
     flat face toward you, legs down: left 3.3V, middle GND, right A1)

  Close the Arduino Serial Monitor before connecting from MATLAB.
*/

const uint8_t PIN_FLEX    = A1;
const uint8_t PIN_FSR1    = A0;
const uint8_t PIN_FSR2    = A2;
const uint8_t PIN_FSR_PWR = 7;     // powers both FSR dividers (~1 mA max)
const uint8_t N_AVG       = 8;

float readAvg(uint8_t pin) {
  analogRead(pin);                 // throw away first read after switching channel
  long s = 0;
  for (uint8_t i = 0; i < N_AVG; i++) s += analogRead(pin);
  return s / (float)N_AVG;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_FSR_PWR, OUTPUT);
  digitalWrite(PIN_FSR_PWR, HIGH);
}

void loop() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 10) return;     // 100 Hz
  last = now;

  float flex = readAvg(PIN_FLEX);
  float f1   = readAvg(PIN_FSR1);
  float f2   = readAvg(PIN_FSR2);

  Serial.print(now);      Serial.print(',');
  Serial.print(flex, 1);  Serial.print(',');
  Serial.print(f1, 1);    Serial.print(',');
  Serial.println(f2, 1);
}
