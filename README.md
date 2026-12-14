# Haptic Stretch Grasper

MAE 6800 project: two FSRs on a laparoscopic grasper measure grip force, and a servo
gives skin-stretch feedback using the QuadStretcher stretch law
(servo = 90 + gain x magnitude x 70, clamped 20-160 deg), or fixed angles per force band.

```
arduino/haptic_range/haptic_range.ino   Arduino code (upload this)
arduino/board_check/board_check.ino     hardware test while building (Serial Monitor)
matlab/GraspApp.m                       MATLAB virtual environment: teach soft/hard, live data, blind test
matlab/HapticGrasper.m                  older MATLAB app with calibration and analysis
cad/                                    Fusion 360 (.f3d) and 3D-print (.stl) files: rack, spur gear,
                                        tactor, servo frame, extension piece
```

## Wiring (Arduino Nano Every or Uno)

```
FSR 1 : 5V -> FSR  -> A0 , 22k A0 -> GND
FSR 2 : 5V -> FSR  -> A2 , 22k A2 -> GND
Flex  : 5V -> flex -> A1 , 22k A1 -> GND   (jaw opening, logged)
Servo 1: signal -> D5, red -> 5V, brown -> GND
Servo 2: signal -> D6, red -> 5V, brown -> GND   (moves opposite to servo 1)
```

## Use

1. In MATLAB, `cd` to `matlab/`, run `HapticGrasper`, pick the port, click **Upload code**
   (uses arduino-cli; it connects automatically afterwards). Close the Arduino Serial Monitor first.
2. **Rest** (grasper open, hands off), then **Max** (squeeze hard 2-3 times).
3. Choose a mode and click **Send settings to Arduino**:
   - *Stretch follows force* (QuadStretcher): stretch grows smoothly with force.
   - *Force bands*: e.g. 10-35 % -> 110 deg, 35-65 % -> 130 deg, 65-100 % -> 160 deg.
4. Squeeze. **Record** and **Save CSV** to keep a trial.
Settings are stored on the Arduino, so it also works without MATLAB.
