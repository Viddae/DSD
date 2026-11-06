#include "HX711.h"

// HX711 circuit wiring
const int LOADCELL_DOUT_PIN = 2;  //output pin for the hx711
const int LOADCELL_SCK_PIN = 3;  //clock pin for the hx711

HX711 hx;  //crea oggetto hx711

void setup() {  //beginning commands at the start of the board
  Serial.begin(9600);  //communication port to read the messages from
  hx.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);  //begin function of hx that initializes the object with the output and clock pins
}

void loop() {  //executes continuously until we turn the board off

  if (hx.is_ready()) {  //checks if hx is connected correctly
    long reading = hx.read();  //waits for the chip to be ready and returns a reading, and writes it inside the "reading" variable
    Serial.print("HX711 reading: ");  //write in the port
    Serial.println(reading);  //writes the "reading"
  } else {
    Serial.println("HX711 not found."); //if not found
  }

  delay(100);  //waits for N ms
  
}
