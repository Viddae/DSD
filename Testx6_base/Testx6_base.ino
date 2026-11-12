#include "HX711.h"

// HX711 circuit wiring
const int LOADCELL_DOUT_PIN_1 = 13;  //output pin for the hx711
const int LOADCELL_DOUT_PIN_2 = 12;  //output pin for the hx711
const int LOADCELL_DOUT_PIN_3 = 14;  //output pin for the hx711
const int LOADCELL_DOUT_PIN_4 = 27;  //output pin for the hx711
const int LOADCELL_DOUT_PIN_5 = 26;  //output pin for the hx711
//const int LOADCELL_DOUT_PIN_6 = 25;  //output pin for the hx711
const int LOADCELL_SCK_PIN = 15;  //clock pin for the hx711

HX711 hx1;  //crea oggetto hx711
HX711 hx2;  //crea oggetto hx711
HX711 hx3;  //crea oggetto hx711
HX711 hx4;  //crea oggetto hx711
HX711 hx5;  //crea oggetto hx711
//HX711 hx6;  //crea oggetto hx711

void setup() {  //beginning commands at the start of the board
  Serial.begin(115200);  //communication port to read the messages from
  hx1.begin(LOADCELL_DOUT_PIN_1, LOADCELL_SCK_PIN);  //begin function of hx that initializes the object with the output and clock pins
  hx2.begin(LOADCELL_DOUT_PIN_2, LOADCELL_SCK_PIN);
  hx3.begin(LOADCELL_DOUT_PIN_3, LOADCELL_SCK_PIN);
  hx4.begin(LOADCELL_DOUT_PIN_4, LOADCELL_SCK_PIN);
  hx5.begin(LOADCELL_DOUT_PIN_5, LOADCELL_SCK_PIN);
  //hx6.begin(LOADCELL_DOUT_PIN_6, LOADCELL_SCK_PIN);
}

void loop() {  //executes continuously until we turn the board off

  if (hx1.is_ready() && hx2.is_ready() && hx3.is_ready() && hx4.is_ready() && hx5.is_ready()/* && hx6.is_ready()*/) {  //checks if hx is connected correctly
    long reading1 = hx1.read_average(10);  //waits for the chip to be ready and returns a reading, and writes it inside the "reading" variable
    long reading2 = hx2.read_average(10);
    long reading3 = hx3.read_average(10);
    long reading4 = hx4.read_average(10);
    long reading5 = hx5.read_average(10);
    //long reading6 = hx6.read_average(10);
    Serial.print((String)"HX711 reading: " + "\n");  //write in the port
    Serial.println((String)"1: " + reading1);  //writes the "reading"
    //Serial.println(reading1);
    Serial.println((String)"2: " + reading2);
    //Serial.println(reading2);
    Serial.println((String)"3: " + reading3);
    //Serial.println(reading3);
    Serial.println((String)"4: " + reading4);
    //Serial.println(reading4);
    Serial.println((String)"5: " + reading5);
    //Serial.println(reading5);
    //Serial.println((String)"6: " + reading6);
    //Serial.println(reading6);
  } else {
    Serial.println("HX711 not found."); //if not found
  }

  delay(1000);  //waits for N ms
  
}
