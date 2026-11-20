#include <Arduino.h>

#define N_SENSORS 12

const int clockPin = 15;
const int doutPins[N_SENSORS] = {16, 17, 5, 18, 19, 21, 22, 26, 25, 33, 32};

uint32_t rawData[N_SENSORS];
bool sensorReady[N_SENSORS];

bool readSensorsOnce() {
	for (int i = 0; i < N_SENSORS; i++) {
		sensorReady[i] = digitalRead(doutPins[i]) == LOW;
		rawData[i] = 0;
	}

	bool anyReady = false;
	for (int i = 0; i < N_SENSORS; i++) {
		anyReady = anyReady || sensorReady[i];
	}
	if (!anyReady) {
		return false;
	}

	for (int bit = 0; bit < 24; bit++) {
		digitalWrite(clockPin, HIGH);
		delayMicroseconds(1);

		for (int i = 0; i < N_SENSORS; i++) {
			rawData[i] = (rawData[i] << 1) |
									 (digitalRead(doutPins[i]) == HIGH ? 1UL : 0UL);
		}

		digitalWrite(clockPin, LOW);
		delayMicroseconds(1);
	}

	// Select Channel A, gain 128 for the next conversion.
	digitalWrite(clockPin, HIGH);
	delayMicroseconds(1);
	digitalWrite(clockPin, LOW);

	return true;
}

void testLoadCells() {
	if (!readSensorsOnce()) {
		Serial.println("TEST,NO_SENSOR_READY");
		return;
	}

	for (int i = 0; i < N_SENSORS; i++) {
		Serial.print("TEST,");
		Serial.print(i + 1);
		Serial.print(",");

		if (!sensorReady[i]) {
			Serial.println("NOT_READY");
			continue;
		}

		if (rawData[i] == 0x000000UL) {
			Serial.println("ALL_ZERO,0");
		}
		else if (rawData[i] == 0xFFFFFFUL) {
			Serial.println("ALL_ONE,16777215");
		}
		else {
			Serial.print("OK,");
			Serial.println((long)rawData[i]);
		}
	}
}

void setup() {
	Serial.begin(115200);

	for (int i = 0; i < N_SENSORS; i++) {
		pinMode(doutPins[i], INPUT);
	}
	pinMode(clockPin, OUTPUT);
	digitalWrite(clockPin, LOW);
}

void loop() {
	testLoadCells();
	delay(1000);
}
