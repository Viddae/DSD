#include <Arduino.h>

#define N_SENSORS 12
#define GRID_COLUMNS 6
#define SERIAL_BAUD 115200
#define COMMAND_BUFFER_SIZE 180
#define TARE_SAMPLES 10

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
int trainingLabel = 0;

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

void printConfigSuccess() {
  Serial.print("OK,CONFIG,");
  Serial.print(clockPin);
  for (int i = 0; i < N_SENSORS; i++) {
    Serial.print(",");
    Serial.print(doutPins[i]);
  }
  Serial.println();
}

void configurePins(int requestedClockPin,
                   const int requestedDoutPins[N_SENSORS]) {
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
    int requestedDoutPins[N_SENSORS];
    if (token == nullptr) {
      printError("BAD_CONFIG,ARGUMENT_COUNT");
      return;
    }
    int requestedClockPin = atoi(token);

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
    int requestedLabel = atoi(token);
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

void setup() {
  Serial.begin(SERIAL_BAUD);
}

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
    if (allReady) return true;
    if (millis() - startTime > 1000) return false;
  }
}

bool readAllSensors() {
  if (!waitForReady()) return false;

  for (int i = 0; i < N_SENSORS; i++) rawData[i] = 0;

  for (int bit = 0; bit < 24; bit++) {
    digitalWrite(clockPin, HIGH);
    delayMicroseconds(1);
    for (int i = 0; i < N_SENSORS; i++) {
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

  for (int i = 0; i < N_SENSORS; i++) {
    if (rawData[i] & 0x800000UL) {
      readings[i] = (int32_t)(rawData[i] | 0xFF000000UL);
    } else {
      readings[i] = (int32_t)rawData[i];
    }
  }
  return true;
}

bool averageReadings(float averages[N_SENSORS]) {
  int64_t totals[N_SENSORS] = {0};
  for (int sample = 0; sample < TARE_SAMPLES; sample++) {
    if (!readAllSensors()) return false;
    for (int i = 0; i < N_SENSORS; i++) totals[i] += readings[i];
  }
  for (int i = 0; i < N_SENSORS; i++) {
    averages[i] = (float)totals[i] / TARE_SAMPLES;
  }
  return true;
}

bool performTare() {
  float averages[N_SENSORS];
  if (!averageReadings(averages)) return false;
  for (int i = 0; i < N_SENSORS; i++) {
    tareOffsets[i] = (int32_t)averages[i];
  }
  tareComplete = true;
  return true;
}

void printTrainingFeatures() {
  float force[N_SENSORS];
  float pressure[N_SENSORS];
  float totalForce = 0.0f;
  float pressureSquaredSum = 0.0f;
  float centerX = 0.0f;
  float centerY = 0.0f;

  for (int i = 0; i < N_SENSORS; i++) {
    int64_t corrected =
        (int64_t)readings[i] - (int64_t)tareOffsets[i];
    if (corrected < 0) corrected = 0;
    force[i] = (float)corrected;
    totalForce += force[i];
  }

  if (totalForce <= 0.0f) {
    Serial.print("TRAIN,");
    Serial.print(millis());
    Serial.print(",0.000000,0.000000,");
    Serial.println(trainingLabel);
    return;
  }

  for (int i = 0; i < N_SENSORS; i++) {
    pressure[i] = force[i] / totalForce;
    pressureSquaredSum += pressure[i] * pressure[i];
    int row = i / GRID_COLUMNS;
    int column = i % GRID_COLUMNS;
    centerX += pressure[i] * (float)column;
    centerY += pressure[i] * (float)row;
  }

  float effectiveSensors =
      pressureSquaredSum > 0.0f ? 1.0f / pressureSquaredSum : 0.0f;
  float spatialVariance = 0.0f;

  for (int i = 0; i < N_SENSORS; i++) {
    int row = i / GRID_COLUMNS;
    int column = i % GRID_COLUMNS;
    float dx = (float)column - centerX;
    float dy = (float)row - centerY;
    spatialVariance += pressure[i] * (dx * dx + dy * dy);
  }

  Serial.print("TRAIN,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(effectiveSensors, 6);
  Serial.print(",");
  Serial.print(spatialVariance, 6);
  Serial.print(",");
  Serial.println(trainingLabel);
}

void loop() {
  readSerialCommands();
  if (!running) return;

  if (readAllSensors()) {
    printTrainingFeatures();

    Serial.print("DATA,");
    Serial.print(millis());
    for (int i = 0; i < N_SENSORS; i++) {
      Serial.print(",");
      Serial.print((long)readings[i] - (long)tareOffsets[i]);
    }
    Serial.println();
  } else {
    Serial.println("ERR,NOT_READY");
  }
}
