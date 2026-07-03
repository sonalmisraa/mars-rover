# Firmware architecture

The firmware is split into three layers:

1. **Hardware abstraction (`RoverSensors`)**
   - Reads the front and right ultrasonic sensors.
   - Reads temperature and humidity from the DHT11.
   - Reads three-axis acceleration from the MPU6050.
   - Applies an ultrasonic timeout so a disconnected sensor cannot freeze the loop.

2. **Navigation (`PathPlanner`)**
   - Runs four-neighbour A* search on a 5 x 5 occupancy grid.
   - Uses Manhattan distance as the admissible heuristic.
   - Stores parent cells and reconstructs the complete start-to-goal path.
   - Is independent of Arduino APIs, allowing native unit tests.

3. **Application (`main.cpp`)**
   - Initializes hardware.
   - Schedules telemetry and planning using `millis()` instead of long blocking delays.
   - Prints the grid, sensor readings and planned route over serial.

## Scope

This repository covers the sensing and path-planning firmware visible in the original project code. Motor-driver commands, wheel encoders, pose estimation and live occupancy-grid updates require additional hardware-specific logic and are intentionally not claimed here.
