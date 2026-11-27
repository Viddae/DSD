#include <Arduino.h>

#define N_SENSORS 10
#define SERIAL_BAUD 115200
#define COMMAND_BUFFER_SIZE 180
#define TARE_SAMPLES 10
#define FALL_GRID_COLUMNS 5
#define FALL_GRID_ROWS 2

#define FALL_SENSOR_THRESHOLD 2000
#define FALL_OCCUPANCY_THRESHOLD 5000
#define FALL_PERSISTENCE_MS 6000UL
#define FALL_SMOOTHING_LAMBDA 0.30f

enum FallState {
  FALL_IDLE,
  FALL_MONITORING,
  FALL_SUSPECTED,
  FALL_CONFIRMED
};

constexpr int CLOCK_PIN = 15;
constexpr int DOUT_PINS[N_SENSORS] = {16, 17, 5, 18, 21, 22, 33, 25, 26, 27};
bool running = false;
char commandBuffer[COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

uint32_t rawData[N_SENSORS];
int32_t readings[N_SENSORS];
int32_t tareOffsets[N_SENSORS];
bool tareComplete = false;
bool activeSensors[N_SENSORS] = {};

FallState fallState = FALL_IDLE;
float smoothedFallProbability = 0.0f;
unsigned long suspectedSinceMs = 0;
unsigned long lastDataMs = 0;
int lastFootClusterCount = 0;
bool lastFallCandidate = false;
bool lastOccupied = false;
float lastRawFallProbability = 0.0f;
int32_t sensorThreshold = FALL_SENSOR_THRESHOLD;
unsigned long persistenceThresholdMs = FALL_PERSISTENCE_MS;
float smoothingLambda = FALL_SMOOTHING_LAMBDA;

bool readAllSensors();
bool averageReadings(float averages[N_SENSORS]);
bool performTare();
void resetActiveSensors();
void updateFallDetection();
void printFallStatus();

void printError(const char *reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

void configurePins() {
  for (int i = 0; i < N_SENSORS; i++) {
    pinMode(DOUT_PINS[i], INPUT);
  }
  pinMode(CLOCK_PIN, OUTPUT);
  digitalWrite(CLOCK_PIN, LOW);
}

void handleCommand(char *command) {
  char *commandName = strtok(command, " \t");
  if (commandName == nullptr) {
    return;
  }

  if (strcmp(commandName, "TARE") == 0) {
    if (running) {
      printError("TARE_WHILE_RUNNING");
      return;
    }
    if (strtok(nullptr, " \t") != nullptr) {
      printError("BAD_TARE,ARGUMENT_COUNT");
      return;
    }
    if (performTare()) {
      Serial.println("OK,TARE");
    } else {
      printError("TARE_NOT_READY");
    }
    return;
  }

  if (strcmp(commandName, "START") == 0) {
    if (!tareComplete && !performTare()) {
      printError("TARE_NOT_READY");
      return;
    }
    running = true;
    fallState = FALL_IDLE;
    smoothedFallProbability = 0.0f;
    suspectedSinceMs = 0;
    resetActiveSensors();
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
    if (token == nullptr || strtok(nullptr, " \t") != nullptr) {
      printError("BAD_SENSOR,ARGUMENT_COUNT");
      return;
    }

    const long requestedThreshold = atol(token);
    if (requestedThreshold <= 0) {
      printError("BAD_SENSOR,RANGE");
      return;
    }

    sensorThreshold = static_cast<int32_t>(requestedThreshold);
    Serial.print("OK,SET_SENSOR,");
    Serial.println(sensorThreshold);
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
    const float requestedLambda = atof(token);
    if (requestedLambda <= 0.0f || requestedLambda > 1.0f) {
      printError("BAD_SMOOTHING,RANGE");
      return;
    }
    smoothingLambda = requestedLambda;
    Serial.print("OK,SET_SMOOTHING,");
    Serial.println(smoothingLambda, 2);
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
  configurePins();
}

// ------------------------------------------------
// Wait until all 10 HX711 are ready
// ------------------------------------------------
bool waitForReady() {

  unsigned long startTime = millis();

  while (true) {
    bool allReady = true;
    for (int i = 0; i < N_SENSORS; i++) {
      if (digitalRead(DOUT_PINS[i]) != LOW) {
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
        if (digitalRead(DOUT_PINS[i]) != LOW) {
          Serial.print(",H");
          Serial.print(i + 1);
          Serial.print("=GPIO");
          Serial.print(DOUT_PINS[i]);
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

    digitalWrite(CLOCK_PIN, HIGH);

    delayMicroseconds(1);

    for (int i = 0; i < N_SENSORS; i++) {
      rawData[i] =
          (rawData[i] << 1) |
          (digitalRead(DOUT_PINS[i]) == HIGH ? 1UL : 0UL);
    }

    digitalWrite(CLOCK_PIN, LOW);
    delayMicroseconds(1);
  }

  digitalWrite(CLOCK_PIN, HIGH);
  delayMicroseconds(1);
  digitalWrite(CLOCK_PIN, LOW);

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
  Serial.print("occupied=");
  Serial.print(lastOccupied ? 1 : 0);
  Serial.print(",");
  Serial.print("foot_clusters=");
  Serial.print(lastFootClusterCount);
  Serial.print(",fall_candidate=");
  Serial.print(lastFallCandidate ? 1 : 0);
  Serial.print(",raw_fall_probability=");
  Serial.print(lastRawFallProbability, 3);
  Serial.print(",smoothed_fall_probability=");
  Serial.println(smoothedFallProbability, 3);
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

void resetActiveSensors() {
  for (int i = 0; i < N_SENSORS; i++) {
    activeSensors[i] = false;
  }
}

void updateFallDetection() {
  bool occupied = false;
  for (int i = 0; i < N_SENSORS; i++) {
    const int64_t corrected = static_cast<int64_t>(readings[i]) -
                              static_cast<int64_t>(tareOffsets[i]);
    if (corrected > FALL_OCCUPANCY_THRESHOLD) {
      occupied = true;
      break;
    }
  }

  if (!occupied) {
    resetActiveSensors();
    fallState = FALL_MONITORING;
    suspectedSinceMs = 0;
    lastFootClusterCount = 0;
    lastFallCandidate = false;
    lastOccupied = false;
    lastRawFallProbability = 0.05f;
    smoothedFallProbability = 0.05f;
    printFallStatus();
    return;
  }

  lastOccupied = true;
  for (int i = 0; i < N_SENSORS; i++) {
    int32_t corrected = (int32_t)((int64_t)readings[i] -
                                  (int64_t)tareOffsets[i]);
    if (corrected < 0) corrected = 0;
    activeSensors[i] = corrected >= sensorThreshold;
  }

  int footClusters = countActiveFootClusters(activeSensors);
  // Two groups is normal; every other count must persist to trigger a fall.
  const bool fallCandidate = footClusters != 2;
  const float rawFallProbability = fallCandidate ? 0.95f : 0.05f;
  lastFootClusterCount = footClusters;
  lastFallCandidate = fallCandidate;
  lastRawFallProbability = rawFallProbability;
  // Lambda weights the previous value: 30% previous, 70% current by default.
  smoothedFallProbability =
      smoothingLambda * smoothedFallProbability +
      (1.0f - smoothingLambda) * rawFallProbability;

  if (fallState != FALL_CONFIRMED) {
    const unsigned long now = millis();
    if (fallCandidate) {
      if (fallState != FALL_SUSPECTED) {
        fallState = FALL_SUSPECTED;
        suspectedSinceMs = now;
      } else if ((unsigned long)(now - suspectedSinceMs) >=
                 persistenceThresholdMs) {
        fallState = FALL_CONFIRMED;
        Serial.println("fall");
        Serial.println("ALERT,FALL_CONFIRMED");
      }
    }
    else {
      if (fallState != FALL_MONITORING) {
        fallState = FALL_MONITORING;
        suspectedSinceMs = 0;
      }
    }
  }

  printFallStatus();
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