#include "sensors.hpp"

#include <Wire.h>

#include "config.hpp"

namespace rover {

RoverSensors::RoverSensors()
    : dht_(config::kDhtPin, config::kDhtType), imu_() {}

bool RoverSensors::begin() {
  pinMode(config::kFrontTrigPin, OUTPUT);
  pinMode(config::kFrontEchoPin, INPUT);
  pinMode(config::kRightTrigPin, OUTPUT);
  pinMode(config::kRightEchoPin, INPUT);

  digitalWrite(config::kFrontTrigPin, LOW);
  digitalWrite(config::kRightTrigPin, LOW);

  dht_.begin();
  Wire.begin();
  imu_.initialize();

  return imu_.testConnection();
}

long RoverSensors::readUltrasonic(uint8_t trigPin, uint8_t echoPin) const {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  const unsigned long duration =
      pulseIn(echoPin, HIGH, config::kUltrasonicTimeoutUs);
  if (duration == 0) {
    return -1;
  }

  return static_cast<long>((duration * 0.0343F) / 2.0F);
}

SensorReadings RoverSensors::read() {
  SensorReadings readings;
  readings.frontDistanceCm =
      readUltrasonic(config::kFrontTrigPin, config::kFrontEchoPin);
  readings.rightDistanceCm =
      readUltrasonic(config::kRightTrigPin, config::kRightEchoPin);
  readings.temperatureC = dht_.readTemperature();
  readings.humidityPercent = dht_.readHumidity();
  imu_.getAcceleration(&readings.accelX, &readings.accelY, &readings.accelZ);
  return readings;
}

}  // namespace rover
