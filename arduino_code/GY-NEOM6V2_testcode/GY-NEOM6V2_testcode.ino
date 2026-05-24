#include <SoftwareSerial.h>

SoftwareSerial gpsSerial(4, 5); // RX, TX (TX of GPS -> RX 4)
String gpsData = "";

void setup() {
  Serial.begin(9600);      // Serial Monitor
  gpsSerial.begin(9600);   // GPS default baud rate
  Serial.println("GPS Test (No Library)");
}

void loop() {
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    if (c == '\n') {        // End of NMEA sentence
      parseGPS(gpsData);
      gpsData = "";
    } else {
      gpsData += c;          // Collect NMEA sentence
    }
  }
}

// Parse only GPGGA sentence for Latitude and Longitude
void parseGPS(String nmea) {
  if (nmea.startsWith("$GPGGA")) {
    int commas[15];                 // Store comma positions
    int index = 0;
    for (int i = 0; i < nmea.length(); i++) {
      if (nmea[i] == ',') {
        commas[index++] = i;
      }
    }
    if (index >= 5) {
      String latStr = nmea.substring(commas[1]+1, commas[2]);
      String ns = nmea.substring(commas[2]+1, commas[3]);
      String lonStr = nmea.substring(commas[3]+1, commas[4]);
      String ew = nmea.substring(commas[4]+1, commas[5]);

      if (latStr.length() == 0 || lonStr.length() == 0) {
        Serial.println("Waiting for GPS fix...");
        return;
      }

      float lat = convertToDecimal(latStr, ns);
      float lon = convertToDecimal(lonStr, ew);

      Serial.print("Latitude: ");
      Serial.println(lat, 6);
      Serial.print("Longitude: ");
      Serial.println(lon, 6);
      Serial.println("----------------");
    }
  }
}

// Convert NMEA format (DDMM.MMMM) to decimal degrees
float convertToDecimal(String raw, String dir) {
  float val = raw.toFloat();
  int degrees = int(val / 100);
  float minutes = val - (degrees * 100);
  float decimal = degrees + minutes / 60.0;

  if (dir == "S" || dir == "W") decimal *= -1;
  return decimal;
}
