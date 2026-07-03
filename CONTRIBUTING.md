# Contributing

1. Create a feature branch.
2. Keep hardware-specific code inside the sensor or actuator layer.
3. Keep path-planning logic independent of Arduino APIs where possible.
4. Run `pio test -e native` before opening a pull request.
5. Confirm the ESP32 firmware builds with `pio run -e esp32dev`.
