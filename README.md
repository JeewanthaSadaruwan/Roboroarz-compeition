# RoboRoarZ Smorphi Maze Robot

Arduino/ESP32 PlatformIO project for a Smorphi Single robot used in a RoboRoarZ maze rescue task.

The project contains several test programs for motors, encoders, ultrasonic sensors, HuskyLens/camera experiments, and final mission flows. The latest mission code is in `src/final4/main.cpp`.

## Hardware

- ESP32 DOIT DevKit V1
- Smorphi Single robot base
- Adafruit Motor Shield / MCP23017 based motor control
- Four wheel encoders using `Encoder.h`
- Three ultrasonic sensors with a shared trigger pin
- Two LEDs
- Optional HuskyLens camera modules used in earlier test folders

## Important Pins

```cpp
#define TRIG_ALL    15
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36

const int LED_1_PIN = 18;
const int LED_2_PIN = 19;
```

## Main Code Folders

- `src/final4` - latest final mission code. Runs the fixed route first, then starts left-wall following.
- `src/final3` - working fixed-route version. Kept as a reference and should not be changed unless needed.
- `src/testing3_2` - simple left-wall-following maze code with ultrasonic filtering and safety fixes.
- `src/movement2` - encoder movement and encoder rotation tuning tests.
- `src/camera` and `src/huskylens_test` - camera/HuskyLens experiments.
- `src/sensor_debug` - ultrasonic sensor checking/debugging.

## Final4 Mission Flow

`final4` does not use the camera before wall following.

The robot executes this fixed movement sequence first:

```text
forward
right
forward
right
forward
left
forward
left
forward
```

After the fixed route:

1. Stores a dummy casualty value: `casualtyCount = 1`
2. Turns GPIO 18 ON and GPIO 19 OFF
3. Waits 5 seconds
4. Turns both LEDs OFF
5. Initializes ultrasonic sensors
6. Starts the left-wall-following algorithm

## Key Final4 Tuning Values

```cpp
const float SEGMENT_1_CM = 13.0;
const float SEGMENT_2_CM = 13.0;
const float SEGMENT_3_CM = 13.0;
const float SEGMENT_4_CM = 13.0;
const float SEGMENT_5_CM = 13.0;

const float TICKS_PER_CM = 31.0;

const long TURN_LEFT_90_TICKS = 220;
const long TURN_RIGHT_90_TICKS = 220;

const float FIXED_WALL_TARGET_CM = 7.0;
const float FRONT_BLOCKED_CM = 10.5;
const float SIDE_WALL_MISSING_CM = 22.0;
const float EMERGENCY_FRONT_CM = 6.5;

const unsigned long RED_CELL_WAIT_MS = 5000;
```

The real maze wall readings used for tuning were about:

- Side wall: `6.4 cm` to `7.3 cm`
- Front blocked wall: `7.5 cm` to `8.4 cm`

## Build And Upload

Install PlatformIO, then build a specific environment:

```powershell
platformio run -e final4
```

Upload:

```powershell
platformio run -e final4 -t upload
```

Open Serial Monitor:

```powershell
platformio device monitor -b 115200
```

Other useful environments:

```powershell
platformio run -e movement2
platformio run -e testing3_2
platformio run -e final3
```

## Notes

- `final3` is the known working fixed-route reference.
- `final4` should match `final3` during the fixed route, then switch to wall following after the 5 second LED wait.
- Ultrasonic sensors are initialized in `final4` only after the fixed route is complete.
- The project intentionally keeps the maze behavior simple. It does not use maze memory, path recording, shortest-path optimization, IMU navigation, or complex state planning.
