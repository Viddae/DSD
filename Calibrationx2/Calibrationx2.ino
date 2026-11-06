#include "HX711.h"

const int LOADCELL_DOUT_PIN_1 = 2;
const int LOADCELL_DOUT_PIN_2 = 4;
const int LOADCELL_SCK_PIN = 3;

HX711 hx1;
HX711 hx2;

// throw away anything left in the serial buffer (e.g. the newline after Enter)
void clearSerial() {
  while (Serial.available()) Serial.read();
}

// block until the user types the given character
void waitForKey(char key) {
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (tolower(c) == tolower(key)) break;
    }
  }
  clearSerial();
}

// block until the user types a number, then return it
float waitForNumber() {
  clearSerial();
  while (!Serial.available()) {}
  float v = Serial.parseFloat();
  clearSerial();
  return v;
}

void setup() {
  Serial.begin(9600);
  hx1.begin(LOADCELL_DOUT_PIN_1, LOADCELL_SCK_PIN);
  hx2.begin(LOADCELL_DOUT_PIN_2, LOADCELL_SCK_PIN);

  // STEP 1: tare
  Serial.println("Remove everything from the scale.");
  Serial.println("Type 't' and press Enter to tare.");
  waitForKey('t');

  hx1.set_scale();   // reset scale factor to 1 (raw units)
  hx1.tare();        // offset = current reading (empty scale)
  hx2.set_scale();
  hx2.tare();
  Serial.println("Tare done.");

  // STEP 2: known weight
  Serial.println();
  Serial.println("Place a KNOWN weight on the scale.");
  Serial.println("Then type its weight in grams (e.g. 500) and press Enter.");
  float knownWeight1 = waitForNumber();
  float knownWeight2 = waitForNumber();

  if (knownWeight <= 0) {
    Serial.println("Invalid weight. Reset the board and try again.");
    while (true) {}
  }

  Serial.println("Measuring...");
  long value = hx.get_value(10);   // average of 20 readings minus offset

  float scaleFactor = value / knownWeight;

  Serial.println();
  Serial.print("Raw value: ");
  Serial.println(value);
  Serial.print("Known weight: ");
  Serial.print(knownWeight);
  Serial.println(" g");
  Serial.print(">>> SCALE FACTOR: ");
  Serial.println(scaleFactor, 4);
  Serial.println("Copy this number into hx.set_scale(...) in your final sketch.");
  Serial.println();

  // apply it so you can verify right away
  hx.set_scale(scaleFactor);
  Serial.println("Live readings with this factor (the known weight should read correctly):");
}

void loop() {
  if (hx.is_ready()) {
    Serial.print("Weight: ");
    Serial.print(hx.get_units(5), 1);
    Serial.println(" g");
  } else {
    Serial.println("HX711 not found.");
  }
  delay(100);
}