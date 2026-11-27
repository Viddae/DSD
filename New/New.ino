#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "pressure_features.h"

constexpr int N_SENSORS = pressure::SENSOR_COUNT;
constexpr int SERIAL_BAUD = 115200;
constexpr int COMMAND_BUFFER_SIZE = 180;
constexpr int TARE_SAMPLES = 10;
constexpr unsigned long FALL_PERSISTENCE_MS = 6000UL;

int clockPin = -1;
int doutPins[N_SENSORS];
bool configured = false;
bool running = false;
bool tareComplete = false;
bool fallCandidateActive = false;
bool fallConfirmed = false;
unsigned long fallCandidateSinceMs = 0;
char commandBuffer[COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

uint32_t rawData[N_SENSORS];
int32_t readings[N_SENSORS];
int32_t tareOffsets[N_SENSORS];

constexpr int KMEANS_MAX_ITERATIONS = 20;

// These are deliberately zero placeholders, not trained coefficients.
// Train them from labeled measurements before using predictions.
constexpr float CLASSIFIER_BIAS = 0.0f;
constexpr float WEIGHT_EFFECTIVE_SENSORS = 0.0f;
constexpr float WEIGHT_CENTER_DISTANCE_GRID_UNITS = 0.0f;
constexpr float CLASSIFICATION_THRESHOLD = 0.5f;
constexpr bool ENABLE_FEATURE_EFFECTIVE_SENSORS = true;
constexpr bool ENABLE_FEATURE_CENTER_DISTANCE = true;

const pressure::FeatureConfig FEATURE_CONFIG = {KMEANS_MAX_ITERATIONS};

bool readAllSensors();
bool averageReadings(float averages[N_SENSORS]);
bool performTare();

bool isUsableDoutPin(int pin) {
  return pin >= 0 && pin <= 39 && !(pin >= 6 && pin <= 11) &&
         pin != 1 && pin != 3;
}

bool isUsableClockPin(int pin) {
  return isUsableDoutPin(pin) && pin <= 33;
}

void printError(const char *reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

void configurePins(int requestedClockPin,
                   const int requestedDoutPins[N_SENSORS]) {
  if (!isUsableClockPin(requestedClockPin)) {
    printError("BAD_CONFIG,CLOCK_PIN");
    return;
  }

  for (int i = 0; i < N_SENSORS; ++i) {
    if (!isUsableDoutPin(requestedDoutPins[i])) {
      printError("BAD_CONFIG,DOUT_PIN");
      return;
    }
    if (requestedDoutPins[i] == requestedClockPin) {
      printError("BAD_CONFIG,CLOCK_EQUALS_DOUT");
      return;
    }
    for (int j = 0; j < i; ++j) {
      if (requestedDoutPins[i] == requestedDoutPins[j]) {
        printError("BAD_CONFIG,DUPLICATE_DOUT");
        return;
      }
    }
  }

  clockPin = requestedClockPin;
  for (int i = 0; i < N_SENSORS; ++i) {
    doutPins[i] = requestedDoutPins[i];
    pinMode(doutPins[i], INPUT);
  }
  pinMode(clockPin, OUTPUT);
  digitalWrite(clockPin, LOW);
  configured = true;
  tareComplete = false;
  Serial.print("OK,CONFIG,");
  Serial.print(clockPin);
  for (int i = 0; i < N_SENSORS; ++i) {
    Serial.print(",");
    Serial.print(doutPins[i]);
  }
  Serial.println();
  Serial.print(
      "DETECT_HEADER,board_time_ms,valid,total_force,effective_sensors,"
      "center1_x_grid,center1_y_grid,center2_x_grid,center2_y_grid,"
      "center_distance_grid_units,two_cluster_error_grid_units_squared,"
      "two_cluster_error_normalized,cluster_force_ratio,logistic_score,"
      "fall_probability,predicted_class,fall_confirmed");
  for (int i = 0; i < N_SENSORS; ++i) {
    Serial.print(",hx");
    Serial.print(i + 1);
  }
  Serial.println();
}

void handleCommand(char *command) {
  char *commandName = strtok(command, " \t");
  if (commandName == nullptr) {
    return;
  }

  if (strcmp(commandName, "CONFIG") == 0) {
    if (running) {
      printError("CONFIG_WHILE_RUNNING");
      return;
    }

    char *token = strtok(nullptr, " \t");
    int requestedDoutPins[N_SENSORS];
    if (token == nullptr) {
      printError("BAD_CONFIG,ARGUMENT_COUNT");
      return;
    }
    const int requestedClockPin = atoi(token);
    for (int i = 0; i < N_SENSORS; ++i) {
      token = strtok(nullptr, " \t");
      if (token == nullptr) {
        printError("BAD_CONFIG,ARGUMENT_COUNT");
        return;
      }
      requestedDoutPins[i] = atoi(token);
    }
    if (strtok(nullptr, " \t") != nullptr) {
      printError("BAD_CONFIG,ARGUMENT_COUNT");
      return;
    }
    configurePins(requestedClockPin, requestedDoutPins);
    return;
  }

  if (strcmp(commandName, "TARE") == 0) {
    if (running) {
      printError("TARE_WHILE_RUNNING");
      return;
    }
    if (!configured) {
      printError("NOT_CONFIGURED");
      return;
    }
    if (strtok(nullptr, " \t") != nullptr) {
      printError("BAD_TARE,ARGUMENT_COUNT");
      return;
    }
    Serial.println(performTare() ? "OK,TARE" : "ERR,TARE_NOT_READY");
    return;
  }

  if (strcmp(commandName, "START") == 0) {
    if (!configured) {
      printError("NOT_CONFIGURED");
      return;
    }
    if (!tareComplete && !performTare()) {
      printError("TARE_NOT_READY");
      return;
    }
    running = true;
    fallCandidateActive = false;
    fallConfirmed = false;
    fallCandidateSinceMs = 0;
    Serial.println("OK,START");
    return;
  }

  if (strcmp(commandName, "STOP") == 0) {
    running = false;
    Serial.println("OK,STOP");
    return;
  }

  printError("UNKNOWN_COMMAND");
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char received = static_cast<char>(Serial.read());
    if (received == '\n' || received == '\r') {
      if (commandLength > 0) {
        commandBuffer[commandLength] = '\0';
        handleCommand(commandBuffer);
        commandLength = 0;
      }
    } else if (commandLength < COMMAND_BUFFER_SIZE - 1) {
      commandBuffer[commandLength++] = received;
    } else {
      commandLength = 0;
      printError("COMMAND_TOO_LONG");
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
}

bool waitForReady() {
  const unsigned long startTime = millis();
  while (true) {
    bool allReady = true;
    for (int i = 0; i < N_SENSORS; ++i) {
      if (digitalRead(doutPins[i]) != LOW) {
        allReady = false;
        break;
      }
    }
    if (allReady) {
      return true;
    }
    if (millis() - startTime > 1000) {
      return false;
    }
  }
}

bool readAllSensors() {
  if (!waitForReady()) {
    return false;
  }

  for (int i = 0; i < N_SENSORS; ++i) {
    rawData[i] = 0;
  }

  for (int bit = 0; bit < 24; ++bit) {
    digitalWrite(clockPin, HIGH);
    delayMicroseconds(1);
    for (int i = 0; i < N_SENSORS; ++i) {
      rawData[i] =
          (rawData[i] << 1) |
          (digitalRead(doutPins[i]) == HIGH ? 1UL : 0UL);
    }
    digitalWrite(clockPin, LOW);
    delayMicroseconds(1);
  }

  digitalWrite(clockPin, HIGH);
  delayMicroseconds(1);
  digitalWrite(clockPin, LOW);

  for (int i = 0; i < N_SENSORS; ++i) {
    if (rawData[i] & 0x800000UL) {
      readings[i] = static_cast<int32_t>(rawData[i] | 0xFF000000UL);
    } else {
      readings[i] = static_cast<int32_t>(rawData[i]);
    }
  }
  return true;
}

bool averageReadings(float averages[N_SENSORS]) {
  int64_t totals[N_SENSORS] = {0};
  for (int sample = 0; sample < TARE_SAMPLES; ++sample) {
    if (!readAllSensors()) {
      return false;
    }
    for (int i = 0; i < N_SENSORS; ++i) {
      totals[i] += readings[i];
    }
  }
  for (int i = 0; i < N_SENSORS; ++i) {
    averages[i] = static_cast<float>(totals[i]) / TARE_SAMPLES;
  }
  return true;
}

bool performTare() {
  float averages[N_SENSORS];
  if (!averageReadings(averages)) {
    return false;
  }
  for (int i = 0; i < N_SENSORS; ++i) {
    tareOffsets[i] = static_cast<int32_t>(averages[i]);
  }
  tareComplete = true;
  return true;
}

void calibrateMeasurements(float forces[N_SENSORS]) {
  for (int i = 0; i < N_SENSORS; ++i) {
    const int64_t corrected =
        static_cast<int64_t>(readings[i]) - tareOffsets[i];
    forces[i] = static_cast<float>(corrected);
  }
}

float logisticProbability(float score) {
  if (score >= 0.0f) {
    const float exponential = expf(-score);
    return 1.0f / (1.0f + exponential);
  }
  const float exponential = expf(score);
  return exponential / (1.0f + exponential);
}

void classifyFall(const pressure::Features &features, float &score,
                  float &probability, int &classification) {
  score = CLASSIFIER_BIAS;
  if (features.valid) {
    if (ENABLE_FEATURE_EFFECTIVE_SENSORS) {
      score += WEIGHT_EFFECTIVE_SENSORS * features.effectiveSensors;
    }
    if (ENABLE_FEATURE_CENTER_DISTANCE) {
      score += WEIGHT_CENTER_DISTANCE_GRID_UNITS *
               features.centerDistanceGridUnits;
    }
    probability = logisticProbability(score);
    classification = probability > CLASSIFICATION_THRESHOLD ? 1 : 0;
  } else {
    score = NAN;
    probability = NAN;
    classification = -1;
  }
}

bool updateFallPersistence(int classification) {
  if (fallConfirmed) {
    return true;
  }
  if (classification != 1) {
    fallCandidateActive = false;
    fallCandidateSinceMs = 0;
    return false;
  }

  const unsigned long now = millis();
  if (!fallCandidateActive) {
    fallCandidateActive = true;
    fallCandidateSinceMs = now;
  } else if ((unsigned long)(now - fallCandidateSinceMs) >=
             FALL_PERSISTENCE_MS) {
    fallConfirmed = true;
  }
  return fallConfirmed;
}

void printClassificationResults(const float forces[N_SENSORS],
                                const pressure::Features &features) {
  float score;
  float probability;
  int classification;
  classifyFall(features, score, probability, classification);
  const bool wasFallConfirmed = fallConfirmed;
  const bool fallIsConfirmed = updateFallPersistence(classification);
  if (!wasFallConfirmed && fallIsConfirmed) {
    Serial.println("ALERT,FALL_CONFIRMED");
  }

  Serial.print("DETECT,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(features.valid ? 1 : 0);
  Serial.print(",");
  Serial.print(features.totalForce, 3);
  Serial.print(",");
  Serial.print(features.effectiveSensors, 6);
  Serial.print(",");
  Serial.print(features.centerX1, 3);
  Serial.print(",");
  Serial.print(features.centerY1, 3);
  Serial.print(",");
  Serial.print(features.centerX2, 3);
  Serial.print(",");
  Serial.print(features.centerY2, 3);
  Serial.print(",");
  Serial.print(features.centerDistanceGridUnits, 3);
  Serial.print(",");
  Serial.print(features.twoClusterErrorGridUnitsSquared, 3);
  Serial.print(",");
  Serial.print(features.twoClusterErrorNormalized, 6);
  Serial.print(",");
  Serial.print(features.clusterForceRatio, 6);
  Serial.print(",");
  Serial.print(score, 6);
  Serial.print(",");
  Serial.print(probability, 6);
  Serial.print(",");
  Serial.print(classification);
  Serial.print(",");
  Serial.print(fallIsConfirmed ? 1 : 0);
  for (int i = 0; i < N_SENSORS; ++i) {
    Serial.print(",");
    Serial.print(forces[i], 3);
  }
  Serial.println();
}

void loop() {
  readSerialCommands();
  if (!running) {
    return;
  }

  if (!readAllSensors()) {
    Serial.println("ERR,NOT_READY");
    return;
  }

  float unfilteredForces[N_SENSORS];
  float forces[N_SENSORS];
  calibrateMeasurements(unfilteredForces);
  pressure::Features features{};
  pressure::calculateFeatures(unfilteredForces, forces, FEATURE_CONFIG,
                              features);
  printClassificationResults(forces, features);
}
