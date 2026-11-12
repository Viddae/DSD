#include <Arduino.h>

#define N_SENSORS 6

// DT pins: Arduino D2-D7
// All six pins belong to the same Arduino port (PORTD)
const int SCK_PIN = 8;

uint32_t rawData[N_SENSORS];
int32_t readings[N_SENSORS];

// ------------------------------------------------
// Initialize
// ------------------------------------------------
void setup() {

  Serial.begin(115200);

  // Configure data pins D2-D7 as inputs
  for (int i = 2; i <= 7; i++) {
    pinMode(i, INPUT);
  }

  // Shared clock
  pinMode(SCK_PIN, OUTPUT);
  digitalWrite(SCK_PIN, LOW);

  Serial.println("Time,S1,S2,S3,S4,S5,S6");
}

// ------------------------------------------------
// Wait until all six HX711 are ready
// ------------------------------------------------
bool waitForReady() {

  unsigned long startTime = millis();

  // D2-D7 correspond to bits 2-7 of PORTD
  while ((PIND & 0xFC) != 0) {

    if (millis() - startTime > 1000) {
      return false;
    }
  }

  return true;
}

// ------------------------------------------------
// Synchronous reading of all six HX711
// ------------------------------------------------
bool readAllSensors() {

  if (!waitForReady()) {
    return false;
  }

  // Reset measurements
  for (int i = 0; i < N_SENSORS; i++) {
    rawData[i] = 0;
  }

  // Read 24 bits from all six sensors
  for (int bit = 0; bit < 24; bit++) {

    // Shared clock HIGH
    digitalWrite(SCK_PIN, HIGH);

    delayMicroseconds(1);

    // Read all six DT pins in one operation
    uint8_t dataPins = PIND;

    // Shared clock LOW
    digitalWrite(SCK_PIN, LOW);

    // Store one bit for each sensor
    for (int i = 0; i < N_SENSORS; i++) {

      uint8_t dataBit = (dataPins >> (i + 2)) & 0x01;

      rawData[i] = (rawData[i] << 1) | dataBit;
    }

    delayMicroseconds(1);
  }

  // 25th clock pulse: select Channel A, gain 128
  digitalWrite(SCK_PIN, HIGH);
  delayMicroseconds(1);
  digitalWrite(SCK_PIN, LOW);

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

// ------------------------------------------------
// Main loop
// ------------------------------------------------
void loop() {

  if (readAllSensors()) {

    Serial.print(millis());

    for (int i = 0; i < N_SENSORS; i++) {
      Serial.print(",");
      Serial.print((long)readings[i]);
    }

    Serial.println();
  }
  else {

    Serial.println("ERROR: Not all HX711 sensors are ready");
  }
}