/*
  hall_stream.ino  -  raw data streamer for the MATLAB HallCalibrator app
  Streams at 100 Hz:  ms,hallRaw,fsrRaw     (hallRaw = average of 8 ADC reads)

  Wiring (Uno R3 / Nano / Nano Every):
    49E (flat face toward you, legs down): left VCC -> 3.3V, middle GND -> GND, right OUT -> A1
    FSR (optional): D7 -> FSR -> A0 -> 10k -> GND
*/

const uint8_t PIN_HALL    = A1;
const uint8_t PIN_FSR     = A0;
const uint8_t PIN_FSR_PWR = 7;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_FSR_PWR, OUTPUT);
  digitalWrite(PIN_FSR_PWR, HIGH);
}

void loop() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 10) return;
  last = now;

  long h = 0, f = 0;
  for (uint8_t i = 0; i < 8; i++) h += analogRead(PIN_HALL);
  for (uint8_t i = 0; i < 4; i++) f += analogRead(PIN_FSR);

  Serial.print(now);          Serial.print(',');
  Serial.print(h / 8.0, 2);   Serial.print(',');
  Serial.println(f / 4.0, 1);
}
