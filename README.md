# Haptic Stretch Feedback for Laparoscopic Grasping

MAE 6800 project: an instrumented laparoscopic grasper that measures grip force and jaw
opening, and drives a skin-stretch tactor (servo) so the user can feel how hard they are
squeezing. Builds on the QuadStretcher serial protocol (`t<N>p<DDD>`, neutral 90 deg,
range 20-160 deg).

## Hardware

| Part | Purpose |
|---|---|
| Arduino Uno R3 | data acquisition + servo control |
| 2x Interlink FSR (one per jaw) | grip force; the two cross-check each other |
| Spectra Symbol flex sensor (taped across the hinge) | jaw opening |
| Seeed Grove servo | skin-stretch haptic tactor |
| 3x 22 kOhm resistors | voltage dividers |

### Wiring (Uno R3)

```
Flex  : 5V -> flex -> A1 , 22k A1 -> GND
FSR 1 : 5V -> FSR  -> A0 , 22k A0 -> GND
FSR 2 : 5V -> FSR  -> A2 , 22k A2 -> GND
Servo : yellow -> D5, red -> 5V, brown -> GND
```

## Software

### Arduino (`arduino/`)

| Sketch | What it does |
|---|---|
| `haptic_range` | **Main haptic loop.** Scales each sensor 0-100 % between a rest and a max reading, then sends the servo to a set angle when FSR force is inside a force band. Settings live in EEPROM. Serial commands: `rest`, `max`, `band N LO HI DEG`, `need any\|both\|1\|2`, `show`. |
| `sensor_stream` | Streams raw `ms,flex,fsr1,fsr2` at 100 Hz for the MATLAB apps. |
| `grasp_classifier` | Two FSRs + displacement sensor -> stiffness (N/mm) -> soft / medium / hard (work in progress). |
| `fsr_servo_stretch` | Single FSR -> servo, QuadStretcher-style mapping. |
| `hall_stream`, `hall_49e_test` | Earlier 49E Hall-sensor displacement work (replaced by the flex sensor). |
| `fsr_motor_test` | First test: N20 encoder motor + DRV8833 + FSR. |

### MATLAB (`matlab/`)

| App | What it does |
|---|---|
| `GrasperCalibrator` | 4-step calibration: flex -> jaw gap (calipers), each FSR -> newtons (kitchen scale), save/load. Needs `sensor_stream`. |
| `BendForceLab` | Records repeated squeeze trials, plots force vs bend, reports repeatability (CV %) and FSR 1 vs FSR 2 agreement. Needs `sensor_stream`. |
| `HallCalibrator` | Earlier Hall-sensor distance calibration wizard. |
| `fsr_motor_live` | Live plot for `fsr_motor_test`. |

Upload the matching sketch and close the Arduino Serial Monitor before connecting from MATLAB.
