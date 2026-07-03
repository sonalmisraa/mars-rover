#pragma once

#include <Arduino.h>
#include <DHT.h>
#include <MPU6050.h>

namespace rover {

struct SensorReadings {
  long frontDistanceCm = -1;
  long rightDistanceCm = -1;
  float temperatureC = NAN;
  float humidityPercent = NAN;
  int16_t accelX = 0;
  int16_t accelY = 0;
  int16_t accelZ = 0;
};

class RoverSensors {
 public:
  RoverSensors();

  bool begin();
  SensorReadings read();

 private:
  long readUltrasonic(uint8_t trigPin, uint8_t echoPin) const;

  DHT dht_;
  MPU6050 imu_;
};

}  // namespace rover
