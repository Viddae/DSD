#include "HX711.h"

// HX711 circuit wiring
const int LOADCELL_DOUT_PIN_1 = 2;  //output pin for the hx711
const int LOADCELL_DOUT_PIN_2 = 4;  //output pin for the hx711
const int LOADCELL_SCK_PIN = 3;  //clock pin for the hx711

HX711 hx1;  //crea oggetto hx711
HX711 hx2;  //crea oggetto hx711

void setup() {  //beginning commands at the start of the board
  Serial.begin(9600);  //communication port to read the messages from
  hx1.begin(LOADCELL_DOUT_PIN_1, LOADCELL_SCK_PIN);  //begin function of hx that initializes the object with the output and clock pins
  hx2.begin(LOADCELL_DOUT_PIN_2, LOADCELL_SCK_PIN);
}

void loop() {  //executes continuously until we turn the board off

  if (hx1.is_ready() && hx2.is_ready()) {  //checks if hx is connected correctly
    long reading1 = hx1.read_average(10);  //waits for the chip to be ready and returns a reading, and writes it inside the "reading" variable
    long reading2 = hx2.read_average(10);
    Serial.print((String)"HX711 reading: " + "\n");  //write in the port
    Serial.println((String)"1: " + reading1);  //writes the "reading"
    //Serial.println(reading1);
    Serial.println((String)"2: " + reading2);
    //Serial.println(reading2);
  } else {
    Serial.println("HX711 not found."); //if not found
  }

  delay(1000);  //waits for N ms
  
}
