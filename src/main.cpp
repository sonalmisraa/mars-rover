#include <Arduino.h>
#include <cmath>

#include "config.hpp"
#include "path_planner.hpp"
#include "sensors.hpp"

namespace {

rover::RoverSensors sensors;
rover::PathPlanner planner;

uint8_t occupancyGrid[rover::kRows][rover::kCols]{};
constexpr rover::Point kStart{0, 0};
constexpr rover::Point kGoal{4, 4};

unsigned long lastSensorReadMs = 0;
unsigned long lastPlanMs = 0;

void loadDemoMap() {
  for (int row = 0; row < rover::kRows; ++row) {
    for (int col = 0; col < rover::kCols; ++col) {
      occupancyGrid[row][col] = 0;
    }
  }

  // Replace these cells with the map produced by the rover's mapping logic.
  occupancyGrid[1][2] = 1;
  occupancyGrid[2][2] = 1;
  occupancyGrid[3][2] = 1;
}

void printDistance(const __FlashStringHelper* label, long valueCm) {
  Serial.print(label);
  if (valueCm < 0) {
    Serial.println(F("timeout"));
  } else {
    Serial.print(valueCm);
    Serial.println(F(" cm"));
  }
}

void printSensorReadings(const rover::SensorReadings& readings) {
  Serial.println(F("\n--- Sensor telemetry ---"));
  printDistance(F("Front distance: "), readings.frontDistanceCm);
  printDistance(F("Right distance: "), readings.rightDistanceCm);

  if (std::isnan(readings.temperatureC) ||
      std::isnan(readings.humidityPercent)) {
    Serial.println(F("DHT11 read failed"));
  } else {
    Serial.print(F("Temperature: "));
    Serial.print(readings.temperatureC, 1);
    Serial.println(F(" C"));
    Serial.print(F("Humidity: "));
    Serial.print(readings.humidityPercent, 1);
    Serial.println(F(" %"));
  }

  Serial.print(F("Acceleration (raw) X/Y/Z: "));
  Serial.print(readings.accelX);
  Serial.print(F(" / "));
  Serial.print(readings.accelY);
  Serial.print(F(" / "));
  Serial.println(readings.accelZ);
}

void printGrid() {
  Serial.println(F("\n--- Occupancy grid ---"));
  for (int row = 0; row < rover::kRows; ++row) {
    for (int col = 0; col < rover::kCols; ++col) {
      if (row == kStart.row && col == kStart.col) {
        Serial.print(F("S "));
      } else if (row == kGoal.row && col == kGoal.col) {
        Serial.print(F("G "));
      } else {
        Serial.print(occupancyGrid[row][col] == 0 ? F(". ") : F("# "));
      }
    }
    Serial.println();
  }
}

void printPlan(const rover::PlanResult& plan) {
  Serial.println(F("\n--- A* path ---"));
  if (!plan.found) {
    Serial.println(F("No path found"));
    return;
  }

  Serial.print(F("Path length: "));
  Serial.println(plan.length);
  for (std::size_t i = 0; i < plan.length; ++i) {
    Serial.print('(');
    Serial.print(plan.path[i].row);
    Serial.print(',');
    Serial.print(plan.path[i].col);
    Serial.print(')');
    Serial.print(i + 1 == plan.length ? '\n' : ' ');
  }
}

}  // namespace

void setup() {
  Serial.begin(rover::config::kSerialBaud);
  delay(500);

  Serial.println(F("TA212 Mars Rover firmware starting"));
  const bool imuConnected = sensors.begin();
  Serial.println(imuConnected ? F("MPU6050 connected")
                              : F("Warning: MPU6050 not detected"));

  loadDemoMap();
  printGrid();
}

void loop() {
  const unsigned long now = millis();

  if (now - lastSensorReadMs >= rover::config::kSensorIntervalMs) {
    lastSensorReadMs = now;
    printSensorReadings(sensors.read());
  }

  if (now - lastPlanMs >= rover::config::kPlannerIntervalMs) {
    lastPlanMs = now;
    printPlan(planner.plan(occupancyGrid, kStart, kGoal));
  }
}
