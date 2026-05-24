/* Combined Sensor System with Tremor Detection
   - MPU6050: Tremor & Movement Detection with Frequency Analysis
   - MAX30102: Heart Rate Monitor
   - NEO6MV2: GPS Location
   - HC-05: Bluetooth Transmission to PC
   All data transmitted via Bluetooth at 115200 baud
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include "MAX30105.h"
#include "heartRate.h"

// Pin Definitions
#define MPU_ADDR 0x68
SoftwareSerial BTSerial(2, 3);    // HC-05: RX=2, TX=3
SoftwareSerial gpsSerial(4, 5);   // GPS: RX=4, TX=5

// Tremor Detection Parameters
#define TREMOR_FREQ_MIN 4.0    // Hz - Parkinson's tremor range
#define TREMOR_FREQ_MAX 6.0    // Hz
#define TREMOR_THRESHOLD 30.0  // Gyroscope threshold for tremor detection (in dps)
#define SAMPLE_RATE 50         // Hz
#define FFT_SIZE 64            // Number of samples for frequency analysis

// Heart Rate Thresholds
#define HR_MIN 50              // BPM
#define HR_MAX 120             // BPM

// MAX30102 Setup
MAX30105 heartSensor;
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute = 0;
int beatAvg = 0;

// GPS Variables
String gpsData = "";
float latitude = 0.0;
float longitude = 0.0;
bool gpsFixed = false;

// MPU6050 Variables
float ax_g = 0, ay_g = 0, az_g = 0;
float gx_dps = 0, gy_dps = 0, gz_dps = 0;
float tempC = 0;

// Tremor Detection Variables
float gyroBuffer[FFT_SIZE];
int bufferIndex = 0;
unsigned long lastSampleTime = 0;
unsigned long sampleInterval = 1000 / SAMPLE_RATE;
bool tremorDetected = false;
float dominantFrequency = 0;
int tremorCount = 0;
unsigned long lastTremorAlert = 0;
#define TREMOR_ALERT_INTERVAL 5000

// Timing
unsigned long lastTransmit = 0;
const unsigned long TRANSMIT_INTERVAL = 500; // Send data every 500ms
bool hrAlertSent = false;

// ========== MPU6050 Functions ==========
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDR, len);
  if (Wire.available() < len) return false;
  for (uint8_t i = 0; i < len; ++i) buf[i] = Wire.read();
  return true;
}

void setupMPU() {
  writeReg(0x6B, 0x80);  // Soft reset
  delay(100);
  writeReg(0x6B, 0x01);  // Wake up
  delay(50);
  writeReg(0x1B, 0x00);  // Gyro ±250 dps
  writeReg(0x1C, 0x00);  // Accel ±2g
  writeReg(0x19, 0x07);  // Sample rate ~125 Hz
  writeReg(0x1A, 0x03);  // DLPF 42Hz
  delay(10);
}

void readMPU() {
  uint8_t buf[14];
  if (!readBytes(0x3B, buf, 14)) {
    return;
  }

  int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
  int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
  int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
  int16_t tempRaw = (int16_t)((buf[6] << 8) | buf[7]);
  int16_t gx = (int16_t)((buf[8] << 8) | buf[9]);
  int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
  int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);

  const float A_SCALE = 16384.0;
  const float G_SCALE = 131.0;
  ax_g = ax / A_SCALE;
  ay_g = ay / A_SCALE;
  az_g = az / A_SCALE;
  gx_dps = gx / G_SCALE;
  gy_dps = gy / G_SCALE;
  gz_dps = gz / G_SCALE;
  tempC = (tempRaw / 340.0) + 36.53;
}

// ========== Tremor Detection Functions ==========
float calculateDominantFrequency() {
  float mean = 0;
  for (int i = 0; i < FFT_SIZE; i++) {
    mean += gyroBuffer[i];
  }
  mean /= FFT_SIZE;
  
  int crossings = 0;
  for (int i = 1; i < FFT_SIZE; i++) {
    if ((gyroBuffer[i-1] < mean && gyroBuffer[i] >= mean) || 
        (gyroBuffer[i-1] >= mean && gyroBuffer[i] < mean)) {
      crossings++;
    }
  }
  
  float frequency = (crossings / 2.0) * SAMPLE_RATE / FFT_SIZE;
  return frequency;
}

void processTremorDetection() {
  // Calculate gyroscope magnitude
  float gyroMag = sqrt(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps);
  
  // Store in buffer for frequency analysis
  gyroBuffer[bufferIndex] = gyroMag;
  bufferIndex++;
  
  // Perform frequency analysis when buffer is full
  if (bufferIndex >= FFT_SIZE) {
    dominantFrequency = calculateDominantFrequency();
    bufferIndex = 0;
    
    // Check if frequency is in Parkinson's tremor range
    if (dominantFrequency >= TREMOR_FREQ_MIN && dominantFrequency <= TREMOR_FREQ_MAX) {
      float avgMag = 0;
      for (int i = 0; i < FFT_SIZE; i++) {
        avgMag += gyroBuffer[i];
      }
      avgMag /= FFT_SIZE;
      
      if (avgMag > TREMOR_THRESHOLD) {
        tremorDetected = true;
        tremorCount++;
        
        // Send alert via Bluetooth (rate limited)
        if (millis() - lastTremorAlert > TREMOR_ALERT_INTERVAL) {
          sendTremorAlert();
          lastTremorAlert = millis();
        }
      } else {
        tremorDetected = false;
      }
    } else {
      tremorDetected = false;
    }
  }
}

void sendTremorAlert() {
  BTSerial.println("*** ALERT: TREMOR DETECTED ***");
  BTSerial.print("Frequency: ");
  BTSerial.print(dominantFrequency, 2);
  BTSerial.println(" Hz (Parkinson's range)");
  BTSerial.print("Tremor Count: ");
  BTSerial.println(tremorCount);
  
  if (gpsFixed) {
    BTSerial.print("Location: ");
    BTSerial.print(latitude, 6);
    BTSerial.print(", ");
    BTSerial.println(longitude, 6);
  } else {
    BTSerial.println("Location: GPS signal not available");
  }
  
  BTSerial.print("Time: ");
  BTSerial.print(millis() / 1000);
  BTSerial.println(" seconds");
  BTSerial.println("==============================");
}

void sendHeartRateAlert(int hr) {
  BTSerial.println("*** ALERT: ABNORMAL HEART RATE ***");
  BTSerial.print("Heart Rate: ");
  BTSerial.print(hr);
  BTSerial.println(" BPM");
  
  if (hr < HR_MIN) {
    BTSerial.println("Status: BELOW NORMAL (Bradycardia)");
  } else if (hr > HR_MAX) {
    BTSerial.println("Status: ABOVE NORMAL (Tachycardia)");
  }
  
  if (gpsFixed) {
    BTSerial.print("Location: ");
    BTSerial.print(latitude, 6);
    BTSerial.print(", ");
    BTSerial.println(longitude, 6);
  } else {
    BTSerial.println("Location: GPS signal not available");
  }
  
  BTSerial.print("Time: ");
  BTSerial.print(millis() / 1000);
  BTSerial.println(" seconds");
  BTSerial.println("==============================");
}

// ========== GPS Functions ==========
float convertToDecimal(String raw, String dir) {
  float val = raw.toFloat();
  int degrees = int(val / 100);
  float minutes = val - (degrees * 100);
  float decimal = degrees + minutes / 60.0;
  if (dir == "S" || dir == "W") decimal *= -1;
  return decimal;
}

void parseGPS(String nmea) {
  if (nmea.startsWith("$GPGGA")) {
    int commas[15];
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

      if (latStr.length() > 0 && lonStr.length() > 0) {
        latitude = convertToDecimal(latStr, ns);
        longitude = convertToDecimal(lonStr, ew);
        gpsFixed = true;
      } else {
        gpsFixed = false;
      }
    }
  }
}

void readGPS() {
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    if (c == '\n') {
      parseGPS(gpsData);
      gpsData = "";
    } else {
      gpsData += c;
    }
  }
}

// ========== Heart Rate Functions ==========
void readHeartRate() {
  long irValue = heartSensor.getIR();
  
  if (checkForBeat(irValue) == true) {
    long delta = millis() - lastBeat;
    lastBeat = millis();

    beatsPerMinute = 60 / (delta / 1000.0);

    if (beatsPerMinute < 255 && beatsPerMinute > 20) {
      rates[rateSpot++] = (byte)beatsPerMinute;
      rateSpot %= RATE_SIZE;

      beatAvg = 0;
      for (byte x = 0; x < RATE_SIZE; x++)
        beatAvg += rates[x];
      beatAvg /= RATE_SIZE;
    }
  }
  
  // Check heart rate thresholds
  if (beatAvg > 0) {
    if (beatAvg < HR_MIN || beatAvg > HR_MAX) {
      if (!hrAlertSent) {
        sendHeartRateAlert(beatAvg);
        hrAlertSent = true;
      }
    } else {
      hrAlertSent = false;
    }
  }
}

// ========== Data Transmission ==========
void transmitData() {
  // Format: MPU|HR|GPS|TREMOR
  BTSerial.print("DATA,");
  
  // MPU6050 Data
  BTSerial.print("MPU,");
  BTSerial.print(ax_g, 3); BTSerial.print(",");
  BTSerial.print(ay_g, 3); BTSerial.print(",");
  BTSerial.print(az_g, 3); BTSerial.print(",");
  BTSerial.print(gx_dps, 2); BTSerial.print(",");
  BTSerial.print(gy_dps, 2); BTSerial.print(",");
  BTSerial.print(gz_dps, 2); BTSerial.print(",");
  BTSerial.print(tempC, 2); BTSerial.print(",");
  
  // Heart Rate Data
  BTSerial.print("HR,");
  BTSerial.print(beatsPerMinute, 1); BTSerial.print(",");
  BTSerial.print(beatAvg); BTSerial.print(",");
  
  // GPS Data
  BTSerial.print("GPS,");
  if (gpsFixed) {
    BTSerial.print(latitude, 6); BTSerial.print(",");
    BTSerial.print(longitude, 6); BTSerial.print(",");
  } else {
    BTSerial.print("NO_FIX,NO_FIX,");
  }
  
  // Tremor Detection Data
  BTSerial.print("TREMOR,");
  BTSerial.print(tremorDetected ? 1 : 0); BTSerial.print(",");
  BTSerial.print(dominantFrequency, 2);
  
  BTSerial.println();
}

// ========== Setup ==========
void setup() {
  Serial.begin(115200);
  BTSerial.begin(115200);
  gpsSerial.begin(9600);  // GPS module typically uses 9600
  Wire.begin();
  
  delay(200);
  Serial.println("=== Multi-Sensor System with Tremor Detection ===");
  
  // Initialize MPU6050
  Serial.println("Initializing MPU6050...");
  setupMPU();
  uint8_t test;
  if (readBytes(0x75, &test, 1)) {
    Serial.print("MPU6050 WHO_AM_I: 0x"); Serial.println(test, HEX);
  }
  
  // Initialize MAX30102
  Serial.println("Initializing MAX30102...");
  if (!heartSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found! Check wiring.");
    while (1);
  }
  heartSensor.setup();
  heartSensor.setPulseAmplitudeRed(0x0A);
  heartSensor.setPulseAmplitudeGreen(0);
  
  Serial.println("GPS initializing (waiting for fix)...");
  Serial.println("HC-05 Bluetooth ready at 115200 baud");
  Serial.println("Tremor Detection: 4-6 Hz (Parkinson's range)");
  Serial.println("=== System Ready ===");
  Serial.println();
  
  delay(500);
}

// ========== Main Loop ==========
void loop() {
  unsigned long currentTime = millis();
  
  // Read GPS continuously
  readGPS();
  
  // Sample MPU6050 at fixed rate for tremor detection
  if (currentTime - lastSampleTime >= sampleInterval) {
    lastSampleTime = currentTime;
    readMPU();
    processTremorDetection();
  }
  
  // Read heart rate
  readHeartRate();
  
  // Transmit data at regular intervals
  if (millis() - lastTransmit >= TRANSMIT_INTERVAL) {
    lastTransmit = millis();
    transmitData();
    
    // Also print to Serial Monitor for debugging
    Serial.print("Accel(g): ");
    Serial.print(ax_g, 2); Serial.print(",");
    Serial.print(ay_g, 2); Serial.print(",");
    Serial.print(az_g, 2);
    Serial.print(" | Gyro(dps): ");
    Serial.print(gx_dps, 1); Serial.print(",");
    Serial.print(gy_dps, 1); Serial.print(",");
    Serial.print(gz_dps, 1);
    Serial.print(" | HR: "); Serial.print(beatAvg);
    Serial.print(" | GPS: ");
    if (gpsFixed) {
      Serial.print(latitude, 6); Serial.print(",");
      Serial.print(longitude, 6);
    } else {
      Serial.print("Waiting...");
    }
    Serial.print(" | Tremor: ");
    Serial.print(tremorDetected ? "YES" : "NO");
    Serial.print(" ("); Serial.print(dominantFrequency, 2); Serial.print(" Hz)");
    Serial.println();
  }
  
  delay(10); // Small delay for stability
}