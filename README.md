# TA212 Mars Rover — Sensor Telemetry and A* Navigation

![C++](https://img.shields.io/badge/C%2B%2B-embedded-blue)
![PlatformIO](https://img.shields.io/badge/build-PlatformIO-orange)
![Board](https://img.shields.io/badge/board-ESP32-green)

Firmware developed for a **TA212 group project** to prototype a Mars-rover navigation subsystem. The code combines environmental and motion sensing with grid-based A* path planning on an ESP32.

## Path-planning demo

![A* path-planning simulation](docs/assets/path-planning-demo.gif)

The animation visualizes the demo occupancy grid used by the firmware. It shows the A* open set, visited cells, selected node and reconstructed route. This is a software simulation, not footage of the physical rover.

## What it does

- Reads two ultrasonic sensors for front/right obstacle-distance telemetry.
- Measures temperature and humidity using a DHT11.
- Reads three-axis acceleration from an MPU6050 IMU.
- Plans a collision-free route on a 5 x 5 occupancy grid using A* search.
- Reconstructs and prints the complete route from start to goal.
- Uses non-blocking `millis()` scheduling and ultrasonic timeouts.
- Includes host-side unit tests for the path-planning module.

## Repository structure

```text
.
├── include/
│   ├── config.hpp          # Pin assignments and timing constants
│   ├── path_planner.hpp    # Hardware-independent A* interface
│   └── sensors.hpp         # Sensor abstraction
├── src/
│   ├── main.cpp            # Firmware entry point
│   ├── path_planner.cpp    # A* search and path reconstruction
│   └── sensors.cpp         # DHT11, MPU6050 and ultrasonic reads
├── test/
│   └── test_path_planner/  # Native unit tests
├── docs/
│   ├── architecture.md
│   └── wiring.md
└── platformio.ini
```

## Hardware

- ESP32 development board
- DHT11 temperature/humidity sensor
- MPU6050 accelerometer/gyroscope module
- Two ultrasonic distance sensors

See [`docs/wiring.md`](docs/wiring.md) before connecting the ultrasonic Echo pins.

## Build and upload

Install [Visual Studio Code](https://code.visualstudio.com/) and the PlatformIO extension, then open the repository as a PlatformIO project.

From the PlatformIO terminal:

```bash
pio run
pio run --target upload
pio device monitor
```

The serial monitor is configured for **115200 baud**.

## Run path-planner tests

```bash
pio test -e native
```

The tests cover:

- A valid route around obstacles
- A blocked goal cell
- An unreachable goal

## Example map

```text
S . . . .
. . # . .
. . # . .
. . # . .
. . . . G
```

`S` is the start cell, `G` is the goal, `#` is an obstacle and `.` is traversable space.

## Improvements over the initial prototype

- Added a bounded timeout to ultrasonic reads.
- Added validation for DHT11 failures and MPU6050 connectivity.
- Used both ultrasonic sensors.
- Replaced repeated blocking delays with timed tasks.
- Separated sensor, planning and application logic.
- Added an explicit A* open set and complete path reconstruction.
- Added native unit tests and continuous integration.

## Current scope and next steps

The repository represents the sensing and route-planning module of the rover. A complete autonomous rover would additionally require motor-driver control, wheel/pose feedback, sensor-to-grid mapping and closed-loop route execution.

Potential extensions:

- Update the occupancy grid from live distance measurements.
- Add heading and pose estimation using the IMU and wheel encoders.
- Convert planned cells into motor commands.
- Re-plan when a new obstacle blocks the current route.
- Log telemetry for later visualization.

## Team project note

This was developed as part of a group project for TA212. Contributions should be described accurately in resumes and interviews, distinguishing personal implementation from the overall team build.
