#pragma once

#include <Arduino.h>
#include <DHT.h>

namespace rover::config {

constexpr uint32_t kSerialBaud = 115200;

constexpr uint8_t kDhtPin = 4;
constexpr uint8_t kDhtType = DHT11;

constexpr uint8_t kFrontTrigPin = 5;
constexpr uint8_t kFrontEchoPin = 18;
constexpr uint8_t kRightTrigPin = 17;
constexpr uint8_t kRightEchoPin = 16;

constexpr unsigned long kUltrasonicTimeoutUs = 30000UL;
constexpr unsigned long kSensorIntervalMs = 2000UL;
constexpr unsigned long kPlannerIntervalMs = 3000UL;

}  // namespace rover::config
