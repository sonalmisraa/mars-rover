# Wiring reference

The pin assignment below matches the firmware configuration for an ESP32 development board.

| Component | Signal | ESP32 pin |
|---|---|---:|
| DHT11 | Data | GPIO 4 |
| Front ultrasonic | Trigger | GPIO 5 |
| Front ultrasonic | Echo | GPIO 18 |
| Right ultrasonic | Trigger | GPIO 17 |
| Right ultrasonic | Echo | GPIO 16 |
| MPU6050 | SDA | GPIO 21 (default I2C) |
| MPU6050 | SCL | GPIO 22 (default I2C) |

## Electrical note

Many HC-SR04 modules drive the Echo line at 5 V, while ESP32 GPIO is a 3.3 V interface. Use an appropriate voltage divider or level shifter on each Echo connection and verify the exact ultrasonic module used in the project.
