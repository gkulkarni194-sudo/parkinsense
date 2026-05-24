#include <SoftwareSerial.h>

SoftwareSerial BTSerial(2, 3); // RX, TX

void setup() {
  Serial.begin(9600);      // Serial Monitor
  BTSerial.begin(9600);    // HC-05 default baud rate
  Serial.println("HC-05 Bluetooth Test");
}

void loop() {
  // Read from HC-05 and send to Serial Monitor
  if (BTSerial.available()) {
    char c = BTSerial.read();
    Serial.write(c);
  }

  // Read from Serial Monitor and send to HC-05
  if (Serial.available()) {
    char c = Serial.read();
    BTSerial.write(c);
  }
}
