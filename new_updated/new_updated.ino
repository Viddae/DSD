#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

#include "pressure_features_update.h"

const char* BOT_TOKEN = "9095734740:AAGqSVA9ldx8EPQiN3qZCCGdIF-dPybVZxU";
const char* CHAT_ID = "496864303";
const char* WIFI_SSID = "wifi";
const char* WIFI_PASSWORD = "pw";

void sendTelegram(const String& text) {
  if (WiFi.status() != WL_CONNECTED) Serial.println("WiFi not connected, cannot send Telegram message.");
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.begin(client, "https://api.telegram.org/bot" + String(BOT_TOKEN) +
                     "/sendMessage?chat_id=" + CHAT_ID + "&text=" + text);
  http.GET();
  http.end();
}

constexpr int N_SENSORS = pressure::SENSOR_COUNT;
constexpr int SERIAL_BAUD = 115200;
constexpr int TARE_SAMPLES = 10;
constexpr int CLOCK_PIN = 15;
constexpr unsigned long FALL_PERSISTENCE_MS = 10000UL;
constexpr unsigned long STAND_PERSISTENCE_MS = 3000UL;
constexpr unsigned long STARTUP_DELAY_MS = 1000UL;

constexpr int DOUT_PINS[N_SENSORS] = {16, 17, 5, 18, 21,
                                      22, 33, 25, 26, 27};
bool running = false;
bool fallCandidateActive = false;  // "Suspected fall" state
bool fallConfirmed = false;
bool fallNoEvidenceActive = false;
unsigned long fallCandidateSinceMs = 0;
unsigned long fallNoEvidenceSinceMs = 0;

uint32_t rawData[N_SENSORS];
int32_t readings[N_SENSORS];
int32_t tareOffsets[N_SENSORS];

constexpr int KMEANS_MAX_ITERATIONS = 20;
constexpr float OCCUPANCY_THRESHOLD_COUNTS = 30000.0f;

// Readings with |value| below this (in ADC counts, after tare) are set to 0.
// Set it just above the noise floor of your sensors. 0 disables the deadband.
constexpr float NOISE_THRESHOLD_COUNTS = 0.0f;

// Logistic regression on raw features:
//   u = b + w_N * N_eff + w_d * d + w_A * spatial_anisotropy
//   P = 1 / (1 + e^-u)
// The anisotropy weight is a placeholder until trained with labeled data.
constexpr float CLASSIFIER_BIAS = -2.2906f;
constexpr float WEIGHT_EFFECTIVE_SENSORS = 0.3064f;
constexpr float WEIGHT_CENTER_DISTANCE_GRID_UNITS = -1.2431f;
constexpr float WEIGHT_SPATIAL_ANISOTROPY = 5.9839f;
constexpr bool ENABLE_FEATURE_EFFECTIVE_SENSORS = true;
constexpr bool ENABLE_FEATURE_CENTER_DISTANCE = true;
constexpr bool ENABLE_FEATURE_SPATIAL_ANISOTROPY = true;

// Smoothing and decision parameters (calibrate experimentally).
// EMA: P_bar_k = lambda * P_k + (1 - lambda) * P_bar_(k-1). lambda = 1 disables it.
constexpr float SMOOTHING_LAMBDA = 0.3f;
constexpr float THRESHOLD = 0.6f;  // classify fall when P_bar >= THRESHOLD

float smoothedProbability = NAN;
bool smoothedInitialized = false;

const pressure::FeatureConfig FEATURE_CONFIG = {KMEANS_MAX_ITERATIONS,
                                                NOISE_THRESHOLD_COUNTS};

bool readAllSensors();
bool averageReadings(float averages[N_SENSORS]);
bool performTare();
void calibrateMeasurements(float forces[N_SENSORS]);
bool hasOccupant(const float forces[N_SENSORS]);

void printError(const char *reason) {
  Serial.print("ERR,");
  Serial.println(reason);
}

void configurePins() {
  for (int i = 0; i < N_SENSORS; ++i) {
    pinMode(DOUT_PINS[i], INPUT);
  }
  pinMode(CLOCK_PIN, OUTPUT);
  digitalWrite(CLOCK_PIN, LOW);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  configurePins();
  delay(STARTUP_DELAY_MS);
  if (!performTare()) {
    printError("TARE_NOT_READY");
    return;
  }
  running = true;
}

bool waitForReady() {
  const unsigned long startTime = millis();
  while (true) {
    bool allReady = true;
    for (int i = 0; i < N_SENSORS; ++i) {
      if (digitalRead(DOUT_PINS[i]) != LOW) {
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
    digitalWrite(CLOCK_PIN, HIGH);
    delayMicroseconds(1);
    for (int i = 0; i < N_SENSORS; ++i) {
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

// Instantaneous score u and probability P for the current frame.
void classifyFall(const pressure::Features &features, float &score,
                  float &probability) {
  if (features.valid) {
    score = CLASSIFIER_BIAS;
    if (ENABLE_FEATURE_EFFECTIVE_SENSORS) {
      score += WEIGHT_EFFECTIVE_SENSORS * features.effectiveSensors;
    }
    if (ENABLE_FEATURE_CENTER_DISTANCE) {
      score += WEIGHT_CENTER_DISTANCE_GRID_UNITS *
               features.centerDistanceGridUnits;
    }
    if (ENABLE_FEATURE_SPATIAL_ANISOTROPY) {
      score += WEIGHT_SPATIAL_ANISOTROPY * features.spatialAnisotropy;
    }
    probability = logisticProbability(score);
  } else {
    score = NAN;
    probability = NAN;
  }
}

// Exponential moving average of P. An invalid frame restarts the average.
void updateSmoothedProbability(bool valid, float probability) {
  if (!valid) {
    smoothedInitialized = false;
    smoothedProbability = NAN;
    return;
  }
  if (!smoothedInitialized) {
    smoothedProbability = probability;
    smoothedInitialized = true;
  } else {
    smoothedProbability = SMOOTHING_LAMBDA * probability + (1.0f - SMOOTHING_LAMBDA) * smoothedProbability;
  }
}

void resetDetectionState() {
  fallCandidateActive = false;
  fallConfirmed = false;
  fallNoEvidenceActive = false;
  fallCandidateSinceMs = 0;
  fallNoEvidenceSinceMs = 0;
  smoothedInitialized = false;
  smoothedProbability = NAN;
}

bool hasOccupant(const float forces[N_SENSORS]) {
  for (int i = 0; i < N_SENSORS; ++i) {
    if (fabsf(forces[i]) > OCCUPANCY_THRESHOLD_COUNTS) {
      return true;
    }
  }
  return false;
}

// Single threshold + persistence:
//  - not suspected: enter "Suspected fall" when P_bar >= THRESHOLD
//  - suspected: leave "Suspected fall" when P_bar < THRESHOLD
//  - confirm the fall after FALL_PERSISTENCE_MS.
// A confirmed fall clears after FALL_PERSISTENCE_MS without fall evidence.
bool updateFallPersistence(bool valid) {
  const unsigned long now = millis();
  const bool fallEvidence = valid && smoothedProbability >= THRESHOLD;

  if (fallConfirmed) {
    if (fallEvidence) {
      fallNoEvidenceActive = false;
      fallNoEvidenceSinceMs = 0;
    } else if (!fallNoEvidenceActive) {
      fallNoEvidenceActive = true;
      fallNoEvidenceSinceMs = now;
    } else if ((unsigned long)(now - fallNoEvidenceSinceMs) >=
               STAND_PERSISTENCE_MS) {
      resetDetectionState();
    }
    return fallConfirmed;
  }

  if (!valid) {
    fallCandidateActive = false;
    fallCandidateSinceMs = 0;
    return false;
  }

  if (!fallCandidateActive) {
    if (smoothedProbability >= THRESHOLD) {
      fallCandidateActive = true;
      fallCandidateSinceMs = now;
    }
  } else if (smoothedProbability < THRESHOLD) {
    fallCandidateActive = false;
    fallCandidateSinceMs = 0;
  } else if ((unsigned long)(now - fallCandidateSinceMs) >=
             FALL_PERSISTENCE_MS) {
    fallConfirmed = true;
    fallCandidateActive = false;
    fallCandidateSinceMs = 0;
  }
  return fallConfirmed;
}

void printClassificationResults(const pressure::Features &features) {
  float score;
  float probability;
  classifyFall(features, score, probability);
  updateSmoothedProbability(features.valid, probability);

  const bool fallIsConfirmed = updateFallPersistence(features.valid);
  Serial.print(fallIsConfirmed ? "FALLEN," : "NOT_FALLEN,");
  if (features.valid) {
    Serial.print(probability * 100.0f, 2);
    Serial.println("%");
  } else {
    Serial.println("N/A");
  }
}

void loop() {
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
  if (!hasOccupant(unfilteredForces)) {
    resetDetectionState();
    Serial.println("NOT_FALLEN,0.00%");
    return;
  }

  pressure::Features features{};
  pressure::calculateFeatures(unfilteredForces, forces, FEATURE_CONFIG,
                              features);
  printClassificationResults(features);
  if (fallConfirmed) {
  sendTelegram("Fall%20Detected");   // %20 = space in a URL
  fallConfirmed = 0;                 // reset so it sends only once
  }
}