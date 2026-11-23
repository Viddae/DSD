#include <Arduino.h>

#define N_SENSORS 12
#define SERIAL_BAUD 115200
#define COMMAND_BUFFER_SIZE 180
#define TARE_SAMPLES 10
#define GRID_COLUMNS 6
#define GRID_ROWS 2

#define DEFAULT_MIN_LOAD 20000
#define DEFAULT_PERSISTENCE_MS 3000
#define DEFAULT_THRESHOLD_HIGH 0.60f
#define DEFAULT_THRESHOLD_LOW 0.30f
#define DEFAULT_SMOOTHING 0.35f

enum FallState {
  FALL_IDLE,
  FALL_MONITORING,
  FALL_SUSPECTED,
  FALL_CONFIRMED
};

int clockPin = -1;
int doutPins[N_SENSORS];
bool configured = false;
bool running = false;
char commandBuffer[COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

uint32_t rawData[N_SENSORS];
int32_t readings[N_SENSORS];
int32_t tareOffsets[N_SENSORS];
bool tareComplete = false;

FallState fallState = FALL_IDLE;
float smoothedFallProbability = 0.0f;
unsigned long suspectedSinceMs = 0;

int32_t minimumLoad = DEFAULT_MIN_LOAD;
unsigned long persistenceMs = DEFAULT_PERSISTENCE_MS;
float thresholdHigh = DEFAULT_THRESHOLD_HIGH;
float thresholdLow = DEFAULT_THRESHOLD_LOW;
float smoothingAlpha = DEFAULT_SMOOTHING;

float meanNeff = 0.0f;
float stdNeff = 1.0f;
float meanVariance = 0.0f;
float stdVariance = 1.0f;
float weightNeff = 1.0f;
float weightVariance = 1.0f;
float scoreBias = 0.0f;
bool modelConfigured = false;

int trainingLabel = -1;

bool readAllSensors();
bool averageReadings(float averages[N_SENSORS]);
bool performTare();
void updateFallDetection();
void printFallStatus();

bool isUsableDoutPin(int pin) {
  return pin >= 0 && pin <= 39 && !(pin >= 6 && pin <= 11) && pin != 1 && pin != 3;
}

bool isUsableClockPin(int pin) {
  return isUsableDoutPin(pin) && pin <= 33;
}

void printError(const char *reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

void printConfigSuccess() {
  Serial.print("OK,CONFIG,");
  Serial.print(clockPin);
  for (int i = 0; i < N_SENSORS; i++) {
    Serial.print(",");
    Serial.print(doutPins[i]);
  }
  Serial.println();
}

void configurePins(int requestedClockPin, const int requestedDoutPins[N_SENSORS]) {
  if (!isUsableClockPin(requestedClockPin)) {
    printError("BAD_CONFIG,CLOCK_PIN");
    return;
  }

  for (int i = 0; i < N_SENSORS; i++) {
    if (!isUsableDoutPin(requestedDoutPins[i])) {
      printError("BAD_CONFIG,DOUT_PIN");
      return;
    }
    if (requestedDoutPins[i] == requestedClockPin) {
      printError("BAD_CONFIG,CLOCK_EQUALS_DOUT");
      return;
    }
    for (int j = 0; j < i; j++) {
      if (requestedDoutPins[i] == requestedDoutPins[j]) {
        printError("BAD_CONFIG,DUPLICATE_DOUT");
        return;
      }
    }
  }

  clockPin = requestedClockPin;
  for (int i = 0; i < N_SENSORS; i++) {
    doutPins[i] = requestedDoutPins[i];
    pinMode(doutPins[i], INPUT);
  }
  pinMode(clockPin, OUTPUT);
  digitalWrite(clockPin, LOW);
  configured = true;
  tareComplete = false;
  printConfigSuccess();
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
    int requestedClockPin;
    int requestedDoutPins[N_SENSORS];
    if (token == nullptr) {
      printError("BAD_CONFIG,ARGUMENT_COUNT");
      return;
    }
    requestedClockPin = atoi(token);

    for (int i = 0; i < N_SENSORS; i++) {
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
    if (performTare()) {
      Serial.println("OK,TARE");
    }
    else {
      printError("TARE_NOT_READY");
    }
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
    fallState = FALL_IDLE;
    smoothedFallProbability = 0.0f;
    suspectedSinceMs = 0;
    Serial.println("OK,START");
    return;
  }

  if (strcmp(commandName, "STOP") == 0) {
    running = false;
    Serial.println("OK,STOP");
    return;
  }

  if (strcmp(commandName, "SET_MODEL") == 0) {
    char *parameters[7];
    for (int i = 0; i < 7; i++) {
      parameters[i] = strtok(nullptr, " \t");
      if (parameters[i] == nullptr) {
        printError("BAD_MODEL,ARGUMENT_COUNT");
        return;
      }
    }
    if (strtok(nullptr, " \t") != nullptr) {
      printError("BAD_MODEL,ARGUMENT_COUNT");
      return;
    }

    float nextMeanNeff = atof(parameters[0]);
    float nextStdNeff = atof(parameters[1]);
    float nextMeanVariance = atof(parameters[2]);
    float nextStdVariance = atof(parameters[3]);
    float nextWeightNeff = atof(parameters[4]);
    float nextWeightVariance = atof(parameters[5]);
    float nextBias = atof(parameters[6]);

    if (nextStdNeff <= 0.0f || nextStdVariance <= 0.0f) {
      printError("BAD_MODEL,NONZERO_STD");
      return;
    }

    meanNeff = nextMeanNeff;
    stdNeff = nextStdNeff;
    meanVariance = nextMeanVariance;
    stdVariance = nextStdVariance;
    weightNeff = nextWeightNeff;
    weightVariance = nextWeightVariance;
    scoreBias = nextBias;
    modelConfigured = true;
    Serial.println("OK,SET_MODEL");
    return;
  }

  if (strcmp(commandName, "SET_MIN_LOAD") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_MIN_LOAD,ARGUMENT_COUNT");
      return;
    }
    minimumLoad = (int32_t)max((long)0, atol(token));
    Serial.print("OK,SET_MIN_LOAD,");
    Serial.println(minimumLoad);
    return;
  }

  if (strcmp(commandName, "SET_THRESHOLDS") == 0) {
    char *highToken = strtok(nullptr, " \t");
    char *lowToken = strtok(nullptr, " \t");
    if (highToken == nullptr || lowToken == nullptr ||
        strtok(nullptr, " \t") != nullptr) {
      printError("BAD_THRESHOLDS,ARGUMENT_COUNT");
      return;
    }
    float nextHigh = atof(highToken);
    float nextLow = atof(lowToken);
    if (nextHigh <= 0.0f || nextHigh >= 1.0f ||
        nextLow <= 0.0f || nextLow >= nextHigh) {
      printError("BAD_THRESHOLDS,RANGE");
      return;
    }
    thresholdHigh = nextHigh;
    thresholdLow = nextLow;
    Serial.println("OK,SET_THRESHOLDS");
    return;
  }

  if (strcmp(commandName, "SET_PERSIST") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_PERSIST,ARGUMENT_COUNT");
      return;
    }
    persistenceMs = (unsigned long)max((long)0, atol(token));
    Serial.print("OK,SET_PERSIST,");
    Serial.println(persistenceMs);
    return;
  }

  if (strcmp(commandName, "SET_SMOOTHING") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_SMOOTHING,ARGUMENT_COUNT");
      return;
    }
    float nextAlpha = atof(token);
    if (nextAlpha <= 0.0f || nextAlpha > 1.0f) {
      printError("BAD_SMOOTHING,RANGE");
      return;
    }
    smoothingAlpha = nextAlpha;
    Serial.println("OK,SET_SMOOTHING");
    return;
  }

  if (strcmp(commandName, "LABEL") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_LABEL,ARGUMENT_COUNT");
      return;
    }
    int nextLabel = atoi(token);
    if (nextLabel != 0 && nextLabel != 1) {
      printError("BAD_LABEL,RANGE");
      return;
    }
    trainingLabel = nextLabel;
    Serial.print("OK,LABEL,");
    Serial.println(trainingLabel);
    return;
  }

  if (strcmp(commandName, "RESET_FALL") == 0) {
    if (strtok(nullptr, " \t") != nullptr) {
      printError("BAD_RESET_FALL,ARGUMENT_COUNT");
      return;
    }
    fallState = FALL_IDLE;
    smoothedFallProbability = 0.0f;
    suspectedSinceMs = 0;
    Serial.println("OK,RESET_FALL");
    return;
  }

  if (strcmp(commandName, "STATUS") == 0) {
    if (strtok(nullptr, " \t") != nullptr) {
      printError("BAD_STATUS,ARGUMENT_COUNT");
      return;
    }
    printFallStatus();
    return;
  }

  printError("UNKNOWN_COMMAND");
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    char received = static_cast<char>(Serial.read());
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

// ------------------------------------------------
// Initialize
// ------------------------------------------------
void setup() {

  Serial.begin(SERIAL_BAUD);
}

// ------------------------------------------------
// Wait until all 12 HX711 are ready
// ------------------------------------------------
bool waitForReady() {

  unsigned long startTime = millis();

  while (true) {
    bool allReady = true;
    for (int i = 0; i < N_SENSORS; i++) {
      if (digitalRead(doutPins[i]) != LOW) {
        allReady = false;
        break;
      }
    }

    if (allReady) {
      return true;
    }

    if (millis() - startTime > 1000) {
      Serial.print("ERR,NOT_READY,PINS");
      for (int i = 0; i < N_SENSORS; i++) {
        if (digitalRead(doutPins[i]) != LOW) {
          Serial.print(",H");
          Serial.print(i + 1);
          Serial.print("=GPIO");
          Serial.print(doutPins[i]);
        }
      }
      Serial.println();
      return false;
    }
  }

  return true;
}

// ------------------------------------------------
// Synchronous reading of all 12 HX711
// ------------------------------------------------
bool readAllSensors() {

  if (!waitForReady()) {
    return false;
  }

  // Reset measurements
  for (int i = 0; i < N_SENSORS; i++) {
    rawData[i] = 0;
  }

  // Read 24 bits from all 12 sensors
  for (int bit = 0; bit < 24; bit++) {

    digitalWrite(clockPin, HIGH);

    delayMicroseconds(1);

    for (int i = 0; i < N_SENSORS; i++) {
      rawData[i] = (rawData[i] << 1) | (digitalRead(doutPins[i]) == HIGH ? 1UL : 0UL);
    }

    digitalWrite(clockPin, LOW);
    delayMicroseconds(1);
  }

  digitalWrite(clockPin, HIGH);
  delayMicroseconds(1);
  digitalWrite(clockPin, LOW);

  // Convert 24-bit two's complement to signed 32-bit values
  for (int i = 0; i < N_SENSORS; i++) {

    if (rawData[i] & 0x800000UL) {
      readings[i] = (int32_t)(rawData[i] | 0xFF000000UL);
    }
    else {
      readings[i] = (int32_t)rawData[i];
    }
  }

  return true;
}

bool averageReadings(float averages[N_SENSORS]) {
  int64_t totals[N_SENSORS] = {0};

  for (int sample = 0; sample < TARE_SAMPLES; sample++) {
    if (!readAllSensors()) {
      return false;
    }
    for (int i = 0; i < N_SENSORS; i++) {
      totals[i] += readings[i];
    }
  }

  for (int i = 0; i < N_SENSORS; i++) {
    averages[i] = (float)totals[i] / TARE_SAMPLES;
  }
  return true;
}

bool performTare() {
  float averages[N_SENSORS];
  if (!averageReadings(averages)) {
    return false;
  }

  for (int i = 0; i < N_SENSORS; i++) {
    tareOffsets[i] = (int32_t)averages[i];
  }
  tareComplete = true;
  return true;
}

void printFallStatus() {
  const char *stateName = "IDLE";
  if (fallState == FALL_MONITORING) stateName = "MONITORING";
  if (fallState == FALL_SUSPECTED) stateName = "SUSPECTED";
  if (fallState == FALL_CONFIRMED) stateName = "FALL_CONFIRMED";

  Serial.print("FALL_STATUS,");
  Serial.print(stateName);
  Serial.print(",");
  Serial.print(smoothedFallProbability, 6);
  Serial.print(",");
  Serial.println(trainingLabel);
}

static float sigmoid(float value) {
  if (value >= 20.0f) return 1.0f;
  if (value <= -20.0f) return 0.0f;
  return 1.0f / (1.0f + exp(-value));
}

void updateFallDetection() {
  float force[N_SENSORS];
  float totalForce = 0.0f;
  float pressure[N_SENSORS];

  for (int i = 0; i < N_SENSORS; i++) {
    int64_t corrected =
        (int64_t)readings[i] - (int64_t)tareOffsets[i];
    if (corrected < 0) corrected = 0;
    force[i] = (float)corrected;
    totalForce += force[i];
  }

  unsigned long now = millis();

  if (totalForce < (float)minimumLoad) {
    if (fallState != FALL_IDLE) {
      fallState = FALL_IDLE;
      smoothedFallProbability = 0.0f;
      suspectedSinceMs = 0;
      printFallStatus();
    }
    return;
  }

  if (fallState == FALL_IDLE) {
    fallState = FALL_MONITORING;
    smoothedFallProbability = 0.0f;
    printFallStatus();
  }

  float pressureSquaredSum = 0.0f;
  float centerX = 0.0f;
  float centerY = 0.0f;

  for (int i = 0; i < N_SENSORS; i++) {
    pressure[i] = force[i] / totalForce;
    pressureSquaredSum += pressure[i] * pressure[i];

    int row = i / GRID_COLUMNS;
    int column = i % GRID_COLUMNS;
    centerX += pressure[i] * (float)column;
    centerY += pressure[i] * (float)row;
  }

  float effectiveSensors =
      (pressureSquaredSum > 0.0f) ? 1.0f / pressureSquaredSum : 0.0f;

  float spatialVariance = 0.0f;
  for (int i = 0; i < N_SENSORS; i++) {
    int row = i / GRID_COLUMNS;
    int column = i % GRID_COLUMNS;
    float dx = (float)column - centerX;
    float dy = (float)row - centerY;
    spatialVariance += pressure[i] * (dx * dx + dy * dy);
  }

  float rawFallProbability = 0.5f;
  if (modelConfigured) {
    float standardizedNeff =
        (effectiveSensors - meanNeff) / stdNeff;
    float standardizedVariance =
        (spatialVariance - meanVariance) / stdVariance;
    float score =
        scoreBias +
        weightNeff * standardizedNeff +
        weightVariance * standardizedVariance;
    rawFallProbability = sigmoid(score);
  }

  smoothedFallProbability =
      smoothingAlpha * rawFallProbability +
      (1.0f - smoothingAlpha) * smoothedFallProbability;

  Serial.print("FEATURES,");
  Serial.print(now);
  Serial.print(",");
  Serial.print(totalForce, 2);
  Serial.print(",");
  Serial.print(effectiveSensors, 6);
  Serial.print(",");
  Serial.print(spatialVariance, 6);
  Serial.print(",");
  Serial.print(centerX, 6);
  Serial.print(",");
  Serial.print(centerY, 6);
  Serial.print(",");
  Serial.print(rawFallProbability, 6);
  Serial.print(",");
  Serial.print(smoothedFallProbability, 6);
  Serial.print(",");
  Serial.println(trainingLabel);

  if (fallState == FALL_CONFIRMED) return;

  if (fallState == FALL_MONITORING &&
      smoothedFallProbability >= thresholdHigh) {
    fallState = FALL_SUSPECTED;
    suspectedSinceMs = now;
    printFallStatus();
  }

  if (fallState == FALL_SUSPECTED) {
    if (smoothedFallProbability <= thresholdLow) {
      fallState = FALL_MONITORING;
      suspectedSinceMs = 0;
      printFallStatus();
    } else if ((unsigned long)(now - suspectedSinceMs) >= persistenceMs) {
      fallState = FALL_CONFIRMED;
      printFallStatus();
      Serial.println("ALERT,FALL_CONFIRMED");
    }
  }
}

// ------------------------------------------------
// Main loop
// ------------------------------------------------
void loop() {

  readSerialCommands();

  if (!running) {
    return;
  }

  if (readAllSensors()) {
    updateFallDetection();

    Serial.print("DATA,");
    Serial.print(millis());

    for (int i = 0; i < N_SENSORS; i++) {
      Serial.print(",");
      if (tareComplete) {
        Serial.print((long)readings[i] - (long)tareOffsets[i]);
      }
      else {
        Serial.print((long)readings[i]);
      }
    }

    Serial.println();
  }
  else {

    Serial.println("ERR,NOT_READY");
  }
}