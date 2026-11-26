#include <Arduino.h>
#define N_SENSORS 10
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

void calibrateMeasurements(float forces[N_SENSORS]) {
  for (int i = 0; i < N_SENSORS; ++i) {
    const int64_t corrected =
        static_cast<int64_t>(readings[i]) - tareOffsets[i];
    forces[i] = static_cast<float>(corrected);
  }
}

void loop() {
  readSerialCommands();
  if (!running) return;

  if (readAllSensors()) {
    float forces[N_SENSORS];
    calibrateMeasurements(forces);

    Serial.print("DATA,");
    Serial.print(millis());
    for (int i = 0; i < N_SENSORS; i++) {
      Serial.print(",");
      Serial.print(forces[i], 3);
    }
    Serial.println();
  } else {
    Serial.println("ERR,NOT_READY");
  }
}
