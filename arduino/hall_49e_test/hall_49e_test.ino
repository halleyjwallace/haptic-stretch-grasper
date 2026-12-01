/*
  hall_49e_test.ino  -  quick check of a 49E linear Hall sensor on A1
  Wiring (flat printed face toward you, legs down):
    left  (VCC) -> 3V3
    middle(GND) -> GND
    right (OUT) -> A1

  Open Tools > Serial Monitor (115200) to read the text,
  or Tools > Serial Plotter to watch the voltage move as you bring the magnet close.

  Expected with NO magnet nearby: ~1.65 V (raw ~338). One magnet pole raises it,
  the other lowers it.
*/

const uint8_t PIN_HALL = A1;

void setup() {
  Serial.begin(115200);
}

void loop() {
  // normal reading (average of 16)
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_HALL);
  int raw = sum / 16;
  float volts = raw * 5.0 / 1023.0;

  const char* status;
  if (raw > 1000)                    status = "TOO_HIGH-A1_sees_5V:_check_A1_is_not_on_5V,_sensor_VCC_on_3V3";
  else if (raw >= 300 && raw <= 380) status = "OK_no_magnet";
  else if (raw < 20)                 status = "NEAR_0V-OUT_not_connected,_or_sensor_unpowered";
  else                               status = "magnet_detected?_(if_no_magnet_and_value_drifts:_A1_not_connected)";

  // Serial Plotter friendly: label:value pairs
  Serial.print("hallVolts:"); Serial.print(volts, 3);
  Serial.print(" expected_no_magnet:1.65");
  Serial.print(" raw:");      Serial.print(raw);
  Serial.print("  ");         Serial.println(status);

  delay(100);
}
