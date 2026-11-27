#include <Arduino.h>

#define N_SENSORS 10
#define SERIAL_BAUD 115200
#define COMMAND_BUFFER_SIZE 180
#define TARE_SAMPLES 10
#define FALL_GRID_COLUMNS 5
#define FALL_GRID_ROWS 2

#define FALL_SENSOR_THRESHOLD 2000
#define FALL_SENSOR_RELEASE_THRESHOLD 1500
#define FALL_SENSOR_MEDIAN_SAMPLES 3
#define FALL_PERSISTENCE_MS 6000UL
#define FALL_SMOOTHING 0.35f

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
int32_t sensorForceHistory[N_SENSORS][FALL_SENSOR_MEDIAN_SAMPLES] = {};
uint8_t sensorHistoryIndex = 0;
bool activeSensors[N_SENSORS] = {};

FallState fallState = FALL_IDLE;
float smoothedFallProbability = 0.0f;
unsigned long suspectedSinceMs = 0;
unsigned long lastDataMs = 0;
int32_t sensorThreshold = FALL_SENSOR_THRESHOLD;
int32_t sensorReleaseThreshold = FALL_SENSOR_RELEASE_THRESHOLD;
unsigned long persistenceThresholdMs = FALL_PERSISTENCE_MS;
float smoothingAlpha = FALL_SMOOTHING;

bool readAllSensors();
bool averageReadings(float averages[N_SENSORS]);
bool performTare();
void resetSensorFilter();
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
    resetSensorFilter();
    Serial.println("OK,START");
    return;
  }

  if (strcmp(commandName, "STOP") == 0) {
    running = false;
    Serial.println("OK,STOP");
    return;
  }

  if (strcmp(commandName, "SET_SENSOR") == 0) {
    char *token = strtok(nullptr, " \t");
    char *releaseToken = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_SENSOR,ARGUMENT_COUNT");
      return;
    }

    const long requestedThreshold = atol(token);
    const long requestedRelease = releaseToken == nullptr
                                      ? static_cast<long>(
                                            (static_cast<int64_t>(
                                                 requestedThreshold) *
                                             3) /
                                            4)
                                      : atol(releaseToken);
    if (requestedThreshold <= 0 || requestedRelease < 0 ||
        requestedRelease >= requestedThreshold) {
      printError("BAD_SENSOR,RANGE");
      return;
    }

    sensorThreshold = static_cast<int32_t>(requestedThreshold);
    sensorReleaseThreshold = static_cast<int32_t>(requestedRelease);
    Serial.print("OK,SET_SENSOR,");
    Serial.print(sensorThreshold);
    Serial.print(",");
    Serial.println(sensorReleaseThreshold);
    return;
  }

  if (strcmp(commandName, "SET_PERSIST") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_PERSIST,ARGUMENT_COUNT");
      return;
    }
    persistenceThresholdMs = (unsigned long)max((long)0, atol(token));
    Serial.print("OK,SET_PERSIST,");
    Serial.println(persistenceThresholdMs);
    return;
  }

  if (strcmp(commandName, "SET_SMOOTHING") == 0) {
    char *token = strtok(nullptr, " \t");
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_SMOOTHING,ARGUMENT_COUNT");
      return;
    }
    float requestedAlpha = atof(token);
    if (requestedAlpha <= 0.0f || requestedAlpha > 1.0f) {
      printError("BAD_SMOOTHING,RANGE");
      return;
    }
    smoothingAlpha = requestedAlpha;
    Serial.print("OK,SET_SMOOTHING,");
    Serial.println(smoothingAlpha, 2);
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
// Wait until all 10 HX711 are ready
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
// Synchronous reading of all 10 HX711
// ------------------------------------------------
bool readAllSensors() {

  if (!waitForReady()) {
    return false;
  }

  // Reset measurements
  for (int i = 0; i < N_SENSORS; i++) {
    rawData[i] = 0;
  }

  // Read 24 bits from all 10 sensors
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
  Serial.print(smoothedFallProbability, 3);
  Serial.println();
}

static int countActiveFootClusters(const bool active[N_SENSORS]) {
  bool visited[N_SENSORS] = {false};
  int clusters = 0;

  for (int i = 0; i < N_SENSORS; i++) {
    if (!active[i] || visited[i]) continue;

    clusters++;
    int stack[N_SENSORS];
    int stackSize = 0;
    stack[stackSize++] = i;
    visited[i] = true;

    while (stackSize > 0) {
      int current = stack[--stackSize];
      int row = current / FALL_GRID_COLUMNS;
      int column = current % FALL_GRID_COLUMNS;

      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          if (dx == 0 && dy == 0) continue;
          int nextRow = row + dy;
          int nextColumn = column + dx;
          if (nextRow < 0 || nextRow >= FALL_GRID_ROWS ||
              nextColumn < 0 || nextColumn >= FALL_GRID_COLUMNS) continue;

          int next = nextRow * FALL_GRID_COLUMNS + nextColumn;
          if (active[next] && !visited[next]) {
            visited[next] = true;
            stack[stackSize++] = next;
          }
        }
      }
    }
  }

  return clusters;
}

static int32_t medianOfThree(int32_t first, int32_t second, int32_t third) {
  if (first > second) {
    const int32_t temporary = first;
    first = second;
    second = temporary;
  }
  if (second > third) {
    const int32_t temporary = second;
    second = third;
    third = temporary;
  }
  if (first > second) {
    const int32_t temporary = first;
    first = second;
    second = temporary;
  }
  return second;
}

void resetSensorFilter() {
  sensorHistoryIndex = 0;
  for (int i = 0; i < N_SENSORS; i++) {
    activeSensors[i] = false;
    for (int sample = 0; sample < FALL_SENSOR_MEDIAN_SAMPLES; sample++) {
      sensorForceHistory[i][sample] = 0;
    }
  }
}

void updateFallDetection() {
  for (int i = 0; i < N_SENSORS; i++) {
    int32_t corrected = (int32_t)((int64_t)readings[i] -
                                  (int64_t)tareOffsets[i]);
    if (corrected < 0) corrected = 0;

    sensorForceHistory[i][sensorHistoryIndex] = corrected;
    const int32_t filteredForce = medianOfThree(
        sensorForceHistory[i][0], sensorForceHistory[i][1],
        sensorForceHistory[i][2]);
    if (!activeSensors[i] && filteredForce >= sensorThreshold) {
      activeSensors[i] = true;
    } else if (activeSensors[i] && filteredForce < sensorReleaseThreshold) {
      activeSensors[i] = false;
    }
  }
  sensorHistoryIndex =
      (sensorHistoryIndex + 1) % FALL_SENSOR_MEDIAN_SAMPLES;

  int footClusters = countActiveFootClusters(activeSensors);
  // Two groups is normal; every other count must persist to trigger a fall.
  const bool fallCandidate = footClusters != 2;
  const float rawFallProbability = fallCandidate ? 0.95f : 0.05f;
  smoothedFallProbability =
      smoothingAlpha * rawFallProbability +
      (1.0f - smoothingAlpha) * smoothedFallProbability;

  if (fallState == FALL_CONFIRMED) return;

  const unsigned long now = millis();
  if (fallCandidate) {
    if (fallState != FALL_SUSPECTED) {
      fallState = FALL_SUSPECTED;
      suspectedSinceMs = now;
      printFallStatus();
    } else if ((unsigned long)(now - suspectedSinceMs) >=
               persistenceThresholdMs) {
      fallState = FALL_CONFIRMED;
      printFallStatus();
      Serial.println("fall");
      Serial.println("ALERT,FALL_CONFIRMED");
    }
  } else {
    if (fallState != FALL_MONITORING) {
      fallState = FALL_MONITORING;
      suspectedSinceMs = 0;
      printFallStatus();
    }
    Serial.println("0");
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
    lastDataMs = millis();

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