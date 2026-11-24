#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "pressure_features.h"

constexpr int N_SENSORS = pressure::SENSOR_COUNT;
constexpr int SERIAL_BAUD = 115200;
constexpr int COMMAND_BUFFER_SIZE = 180;
constexpr int TARE_SAMPLES = 10;

int clockPin = -1;
int doutPins[N_SENSORS];
bool configured = false;
bool running = false;
bool tareComplete = false;
bool calibrationValid = true;
char commandBuffer[COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

uint32_t rawData[N_SENSORS];
int32_t readings[N_SENSORS];
int32_t tareOffsets[N_SENSORS];
int trainingLabel = 0;

// Use known-weight calibration to replace 1.0 with each sensor's conversion
// factor. Until then, forces are in tare-corrected HX711 count units.
constexpr float SENSOR_SCALE[N_SENSORS] = {
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
constexpr float MIN_FORCE_THRESHOLD = 0.0f;
constexpr float SENSOR_SPACING_X_MM = 1.0f;  // PLACEHOLDER: set measured spacing.
constexpr float SENSOR_SPACING_Y_MM = 1.0f;  // PLACEHOLDER: set measured spacing.
constexpr int KMEANS_MAX_ITERATIONS = 20;

// These are deliberately zero placeholders, not trained coefficients.
// Train them from labeled measurements before using predictions.
constexpr float CLASSIFIER_BIAS = 0.0f;
constexpr float WEIGHT_EFFECTIVE_SENSORS = 0.0f;
constexpr float WEIGHT_CENTER_DISTANCE_MM = 0.0f;
constexpr float WEIGHT_TWO_CLUSTER_ERROR_NORMALIZED = 0.0f;
constexpr float WEIGHT_CLUSTER_FORCE_RATIO = 0.0f;
constexpr float CLASSIFICATION_THRESHOLD = 0.5f;
constexpr bool ENABLE_FEATURE_EFFECTIVE_SENSORS = true;
constexpr bool ENABLE_FEATURE_CENTER_DISTANCE = true;
constexpr bool ENABLE_FEATURE_TWO_CLUSTER_ERROR = true;
constexpr bool ENABLE_FEATURE_CLUSTER_FORCE_RATIO = true;

const pressure::FeatureConfig FEATURE_CONFIG = {
    SENSOR_SPACING_X_MM,
    SENSOR_SPACING_Y_MM,
    MIN_FORCE_THRESHOLD,
    KMEANS_MAX_ITERATIONS};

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
  Serial.println(
      "FRAME_HEADER,board_time_ms,valid,total_force,effective_sensors,"
      "center1_x_mm,center1_y_mm,center2_x_mm,center2_y_mm,"
      "center_distance_mm,two_cluster_error_mm2,"
      "two_cluster_error_normalized,cluster_force_ratio,logistic_score,"
      "fall_probability,predicted_class,label,F0,F1,F2,F3,F4,F5,F6,F7,F8,F9,"
      "F10,F11");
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
    if (!calibrationValid) {
      printError("BAD_CALIBRATION,SCALE_FACTOR");
      return;
    }
    if (!tareComplete && !performTare()) {
      printError("TARE_NOT_READY");
      return;
    }
    running = true;
    trainingLabel = 0;
    Serial.println("OK,START");
    return;
  }

  if (strcmp(commandName, "STOP") == 0) {
    running = false;
    Serial.println("OK,STOP");
    return;
  }

  if (strcmp(commandName, "LABEL") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_LABEL,ARGUMENT_COUNT");
      return;
    }
    const int requestedLabel = atoi(token);
    if (requestedLabel != 0 && requestedLabel != 1) {
      printError("BAD_LABEL,RANGE");
      return;
    }
    trainingLabel = requestedLabel;
    Serial.print("OK,LABEL,");
    Serial.println(trainingLabel);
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
  for (int i = 0; i < N_SENSORS; ++i) {
    if (!isfinite(SENSOR_SCALE[i]) || SENSOR_SCALE[i] <= 0.0f) {
      calibrationValid = false;
      Serial.print("ERR,BAD_SCALE_FACTOR,");
      Serial.println(i);
    }
  }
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
    forces[i] = static_cast<float>(corrected) * SENSOR_SCALE[i];
  }
}

float calculateLegacySpatialVariance(const float forces[N_SENSORS],
                                     float totalForce) {
  if (!(totalForce > 0.0f)) {
    return 0.0f;
  }

  float centerX = 0.0f;
  float centerY = 0.0f;
  for (int i = 0; i < N_SENSORS; ++i) {
    const float pressure = forces[i] / totalForce;
    centerX += pressure * static_cast<float>(i % pressure::GRID_COLUMNS);
    centerY += pressure * static_cast<float>(i / pressure::GRID_COLUMNS);
  }

  float variance = 0.0f;
  for (int i = 0; i < N_SENSORS; ++i) {
    const float pressure = forces[i] / totalForce;
    const float dx = static_cast<float>(i % pressure::GRID_COLUMNS) - centerX;
    const float dy = static_cast<float>(i / pressure::GRID_COLUMNS) - centerY;
    variance += pressure * (dx * dx + dy * dy);
  }
  return variance;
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
      score += WEIGHT_CENTER_DISTANCE_MM * features.centerDistanceMm;
    }
    if (ENABLE_FEATURE_TWO_CLUSTER_ERROR) {
      score += WEIGHT_TWO_CLUSTER_ERROR_NORMALIZED *
               features.twoClusterErrorNormalized;
    }
    if (ENABLE_FEATURE_CLUSTER_FORCE_RATIO) {
      score += WEIGHT_CLUSTER_FORCE_RATIO * features.clusterForceRatio;
    }
    probability = logisticProbability(score);
    classification = probability > CLASSIFICATION_THRESHOLD ? 1 : 0;
  } else {
    score = 0.0f;
    probability = 0.0f;
    classification = 0;
  }
}

void printLegacyLoggerRows(const float forces[N_SENSORS],
                           const pressure::Features &features) {
  Serial.print("TRAIN,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(features.valid ? features.effectiveSensors : 0.0f, 6);
  Serial.print(",");
  Serial.print(calculateLegacySpatialVariance(forces, features.totalForce), 6);
  Serial.print(",");
  Serial.println(trainingLabel);

  Serial.print("DATA,");
  Serial.print(millis());
  for (int i = 0; i < N_SENSORS; ++i) {
    Serial.print(",");
    Serial.print(static_cast<long>(readings[i]) -
                 static_cast<long>(tareOffsets[i]));
  }
  Serial.println();
}

void printClassificationResults(const float forces[N_SENSORS],
                                const pressure::Features &features) {
  float score;
  float probability;
  int classification;
  classifyFall(features, score, probability, classification);

  Serial.print("FRAME,");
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
  Serial.print(features.centerDistanceMm, 3);
  Serial.print(",");
  Serial.print(features.twoClusterErrorMm2, 3);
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
  Serial.print(trainingLabel);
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
  printLegacyLoggerRows(forces, features);
  printClassificationResults(forces, features);
}
