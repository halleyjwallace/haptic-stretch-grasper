# Haptic Stretch Grasper

MAE 6800 project: two FSRs on a laparoscopic grasper measure grip force, and a servo
gives skin-stretch feedback. When force falls in a set range (band), the servo turns
to that band's angle.

```
arduino/haptic_range/haptic_range.ino   Arduino code (upload this)
matlab/HapticGrasper.m                  MATLAB app (one screen)
```

## Wiring (Arduino Uno)

```
FSR 1 : 5V -> FSR  -> A0 , 22k A0 -> GND
FSR 2 : 5V -> FSR  -> A2 , 22k A2 -> GND
Flex  : 5V -> flex -> A1 , 22k A1 -> GND   (jaw opening, logged)
Servo : yellow -> D5, red -> 5V, brown -> GND
```

## Use

1. Upload `haptic_range.ino`. Close the Arduino Serial Monitor.
2. In MATLAB, run `HapticGrasper` and click **Connect**.
3. **Rest** (grasper open, hands off), then **Max** (squeeze hard 2-3 times).
4. Edit the force bands, choose *Either* or *Both* FSRs, click **Send bands to Arduino**.
5. Squeeze. **Record** and **Save CSV** to keep a trial.

Default bands: 10-35 % -> 110 deg, 35-65 % -> 130 deg, 65-100 % -> 160 deg, otherwise 90 deg.
Settings are stored on the Arduino, so it also works without MATLAB.
