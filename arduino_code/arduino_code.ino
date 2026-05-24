#include <Wire.h>
#include <SoftwareSerial.h>

// Sensor I2C Addresses
#define MPU 0x68
#define MAX30102 0x57

// Pin Definitions
#define BT_RX 10
#define BT_TX 11
#define GPS_RX 8
#define GPS_TX 9

// Tremor Detection Parameters
#define TREMOR_FREQ_MIN 4.0    // Hz - Parkinson's tremor range
#define TREMOR_FREQ_MAX 6.0    // Hz
#define TREMOR_THRESHOLD 3000  // Gyroscope threshold for tremor detection
#define SAMPLE_RATE 50         // Hz
#define FFT_SIZE 64            // Number of samples for frequency analysis

// Heart Rate Thresholds
#define HR_MIN 50              // BPM
#define HR_MAX 120             // BPM
#define HR_SAMPLE_SIZE 10      // Number of samples for HR averaging

// Software Serial for Bluetooth and GPS
SoftwareSerial bluetooth(BT_RX, BT_TX);
SoftwareSerial gpsSerial(GPS_RX, GPS_TX);

// Data buffers for frequency analysis
float gyroBuffer[FFT_SIZE];
int bufferIndex = 0;
unsigned long lastSampleTime = 0;
unsigned long sampleInterval = 1000 / SAMPLE_RATE; // 20ms for 50Hz

// Tremor detection variables
bool tremorDetected = false;
float dominantFrequency = 0;
int tremorCount = 0;
unsigned long lastTremorAlert = 0;
#define TREMOR_ALERT_INTERVAL 5000 // Send alert every 5 seconds max

// Heart rate variables
uint32_t irBuffer[HR_SAMPLE_SIZE];
int hrBufferIndex = 0;
uint32_t lastBeatTime = 0;
int beatCount = 0;
int heartRate = 0;
bool hrAlertSent = false;
uint32_t lastIRValue = 0;
bool fingerDetected = false;
#define IR_THRESHOLD 50000 // Threshold for finger detection

// GPS variables
String gpsData = "";
double latitude = 0.0;
double longitude = 0.0;
bool gpsValid = false;

// Timing variables
unsigned long lastDataLog = 0;
unsigned long dataLogInterval = 1000; // Log every 1 second
unsigned long lastHeartCheck = 0;
#define HEART_CHECK_INTERVAL 100 // Check heart every 100ms

void setup() {
  Serial.begin(9600);      // For data logging to computer
  bluetooth.begin(9600);   // HC-05 default baud rate
  gpsSerial.begin(9600);   // GPS module baud rate
  Wire.begin();
  
  Serial.println("===========================================");
  Serial.println("Parkinson's Tremor Detection System v1.0");
  Serial.println("===========================================");
  
  // Initialize MPU6050
  initMPU6050();
  delay(100);
  
  // Initialize MAX30102
  initMAX30102();
  delay(100);
  
  // Initialize Bluetooth
  bluetooth.println("===========================================");
  bluetooth.println("System Initialized");
  bluetooth.println("===========================================");
  
  // Print CSV header to Serial
  Serial.println("\nCSV Data Output:");
  Serial.println("Timestamp,AccelX,AccelY,AccelZ,GyroX,GyroY,GyroZ,HeartRate,Latitude,Longitude,TremorDetected,TremorFrequency");
  
  delay(1000);
}

void loop() {
  unsigned long currentTime = millis();
  
  // Read and parse GPS data
  readGPS();
  
  // Sample MPU6050 at fixed rate (50Hz)
  if (currentTime - lastSampleTime >= sampleInterval) {
    lastSampleTime = currentTime;
    
    // Read MPU6050 data
    int16_t ax, ay, az, gx, gy, gz;
    readMPU6050(&ax, &ay, &az, &gx, &gy, &gz);
    
    // Calculate gyroscope magnitude for tremor detection
    float gyroMag = sqrt((float)gx * gx + (float)gy * gy + (float)gz * gz);
    
    // Store in buffer for frequency analysis
    gyroBuffer[bufferIndex] = gyroMag;
    bufferIndex++;
    
    // Perform frequency analysis when buffer is full
    if (bufferIndex >= FFT_SIZE) {
      dominantFrequency = calculateDominantFrequency();
      bufferIndex = 0;
      
      // Check if frequency is in Parkinson's tremor range and magnitude exceeds threshold
      if (dominantFrequency >= TREMOR_FREQ_MIN && dominantFrequency <= TREMOR_FREQ_MAX) {
        float avgMag = 0;
        for (int i = 0; i < FFT_SIZE; i++) {
          avgMag += gyroBuffer[i];
        }
        avgMag /= FFT_SIZE;
        
        if (avgMag > TREMOR_THRESHOLD) {
          tremorDetected = true;
          tremorCount++;
          
          // Send Bluetooth alert (with rate limiting)
          if (currentTime - lastTremorAlert > TREMOR_ALERT_INTERVAL) {
            sendTremorAlert();
            lastTremorAlert = currentTime;
          }
        } else {
          tremorDetected = false;
        }
      } else {
        tremorDetected = false;
      }
    }
    
    // Log data to Serial (CSV format) every dataLogInterval
    if (currentTime - lastDataLog >= dataLogInterval) {
      lastDataLog = currentTime;
      logDataToSerial(currentTime, ax, ay, az, gx, gy, gz);
    }
  }
  
  // Read heart rate from MAX30102 at separate interval
  if (currentTime - lastHeartCheck >= HEART_CHECK_INTERVAL) {
    lastHeartCheck = currentTime;
    readHeartRate();
    
    // Check heart rate thresholds (only if we have valid readings)
    if (heartRate > 0 && fingerDetected) {
      if (heartRate < HR_MIN || heartRate > HR_MAX) {
        if (!hrAlertSent) {
          sendHeartRateAlert(heartRate);
          hrAlertSent = true;
        }
      } else {
        hrAlertSent = false; // Reset alert flag when HR returns to normal
      }
    }
  }
  
  delay(5); // Small delay for stability
}

void initMPU6050() {
  Serial.println("Initializing MPU6050...");
  
  // Wake up MPU6050
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);  // PWR_MGMT_1 register
  Wire.write(0x00);  // Set to zero (wakes up the MPU6050)
  byte error = Wire.endTransmission();
  
  if (error != 0) {
    Serial.println("ERROR: MPU6050 not found!");
    bluetooth.println("ERROR: MPU6050 not found!");
    return;
  }
  
  delay(100);
  
  // Configure gyroscope range: ±250 deg/s
  Wire.beginTransmission(MPU);
  Wire.write(0x1B);  // GYRO_CONFIG register
  Wire.write(0x00);  // FS_SEL = 0 (±250 deg/s)
  Wire.endTransmission();
  
  // Configure accelerometer range: ±2g
  Wire.beginTransmission(MPU);
  Wire.write(0x1C);  // ACCEL_CONFIG register
  Wire.write(0x00);  // AFS_SEL = 0 (±2g)
  Wire.endTransmission();
  
  // Set sample rate divider for ~50Hz output
  Wire.beginTransmission(MPU);
  Wire.write(0x19);  // SMPLRT_DIV register
  Wire.write(19);    // Sample Rate = 1kHz/(1+19) = 50Hz
  Wire.endTransmission();
  
  // Configure Digital Low Pass Filter
  Wire.beginTransmission(MPU);
  Wire.write(0x1A);  // CONFIG register
  Wire.write(0x03);  // DLPF_CFG = 3 (~44Hz)
  Wire.endTransmission();
  
  Serial.println("MPU6050 Initialized Successfully!");
  bluetooth.println("MPU6050: OK");
}

void initMAX30102() {
  Serial.println("Initializing MAX30102...");
  
  // Check if MAX30102 is responding
  Wire.beginTransmission(MAX30102);
  byte error = Wire.endTransmission();
  
  if (error != 0) {
    Serial.println("WARNING: MAX30102 not responding. Check connections.");
    bluetooth.println("WARNING: MAX30102 not found");
    return;
  }
  
  // Reset MAX30102
  Wire.beginTransmission(MAX30102);
  Wire.write(0x09); // Mode configuration register
  Wire.write(0x40); // Reset bit
  Wire.endTransmission();
  delay(100);
  
  // Configure interrupt enable
  Wire.beginTransmission(MAX30102);
  Wire.write(0x02); // Interrupt enable 1
  Wire.write(0xC0); // Enable FIFO almost full and new data ready
  Wire.endTransmission();
  
  // Configure FIFO
  Wire.beginTransmission(MAX30102);
  Wire.write(0x08); // FIFO configuration
  Wire.write(0x4F); // Sample averaging = 4, FIFO rollover enabled
  Wire.endTransmission();
  
  // Configure Mode
  Wire.beginTransmission(MAX30102);
  Wire.write(0x09); // Mode configuration
  Wire.write(0x03); // SpO2 mode (Red + IR)
  Wire.endTransmission();
  
  // Configure SpO2 settings
  Wire.beginTransmission(MAX30102);
  Wire.write(0x0A); // SpO2 configuration
  Wire.write(0x27); // SPO2_ADC range = 4096nA, Sample rate = 100Hz, LED pulse width = 411us
  Wire.endTransmission();
  
  // Configure LED pulse amplitudes
  Wire.beginTransmission(MAX30102);
  Wire.write(0x0C); // LED1 (Red) pulse amplitude
  Wire.write(0x24); // 7.0mA
  Wire.endTransmission();
  
  Wire.beginTransmission(MAX30102);
  Wire.write(0x0D); // LED2 (IR) pulse amplitude
  Wire.write(0x24); // 7.0mA
  Wire.endTransmission();
  
  Serial.println("MAX30102 Initialized Successfully!");
  bluetooth.println("MAX30102: OK");
}

void readMPU6050(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy, int16_t* gz) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B); // Starting register for Accel data (ACCEL_XOUT_H)
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);
  
  if (Wire.available() >= 14) {
    *ax = (Wire.read() << 8) | Wire.read();
    *ay = (Wire.read() << 8) | Wire.read();
    *az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read(); // Skip temperature readings
    *gx = (Wire.read() << 8) | Wire.read();
    *gy = (Wire.read() << 8) | Wire.read();
    *gz = (Wire.read() << 8) | Wire.read();
  } else {
    // If data not available, set to zero
    *ax = *ay = *az = *gx = *gy = *gz = 0;
  }
}

void readHeartRate() {
  // Read FIFO write pointer
  Wire.beginTransmission(MAX30102);
  Wire.write(0x04); // FIFO write pointer
  Wire.endTransmission(false);
  Wire.requestFrom(MAX30102, 1);
  byte writePtr = Wire.read();
  
  // Read FIFO read pointer
  Wire.beginTransmission(MAX30102);
  Wire.write(0x06); // FIFO read pointer
  Wire.endTransmission(false);
  Wire.requestFrom(MAX30102, 1);
  byte readPtr = Wire.read();
  
  // Calculate number of samples available
  int numSamples = writePtr - readPtr;
  if (numSamples < 0) numSamples += 32; // FIFO size is 32
  
  if (numSamples > 0) {
    // Read IR value from FIFO
    Wire.beginTransmission(MAX30102);
    Wire.write(0x07); // FIFO data register
    Wire.endTransmission(false);
    Wire.requestFrom(MAX30102, 6); // Read both RED and IR (3 bytes each)
    
    if (Wire.available() >= 6) {
      // Read RED LED data (we'll skip it for now)
      Wire.read(); Wire.read(); Wire.read();
      
      // Read IR LED data
      uint32_t irValue = 0;
      irValue = (uint32_t)Wire.read() << 16;
      irValue |= (uint32_t)Wire.read() << 8;
      irValue |= (uint32_t)Wire.read();
      irValue &= 0x3FFFF; // 18-bit data
      
      // Check if finger is detected
      if (irValue > IR_THRESHOLD) {
        fingerDetected = true;
        
        // Simple beat detection using derivative
        if (lastIRValue > 0) {
          int32_t delta = (int32_t)irValue - (int32_t)lastIRValue;
          
          // Detect rising edge (heartbeat)
          if (delta > 1000 && (millis() - lastBeatTime) > 300) { // Minimum 200 BPM
            unsigned long beatInterval = millis() - lastBeatTime;
            lastBeatTime = millis();
            
            // Calculate instantaneous heart rate
            if (beatInterval > 300 && beatInterval < 2000) { // Valid range: 30-200 BPM
              int instantHR = 60000 / beatInterval;
              
              // Add to buffer for averaging
              irBuffer[hrBufferIndex] = instantHR;
              hrBufferIndex = (hrBufferIndex + 1) % HR_SAMPLE_SIZE;
              beatCount++;
              
              // Calculate average HR after enough beats
              if (beatCount >= HR_SAMPLE_SIZE) {
                int sum = 0;
                for (int i = 0; i < HR_SAMPLE_SIZE; i++) {
                  sum += irBuffer[i];
                }
                heartRate = sum / HR_SAMPLE_SIZE;
              }
            }
          }
        }
        lastIRValue = irValue;
      } else {
        fingerDetected = false;
        lastIRValue = 0;
        beatCount = 0;
      }
    }
  }
}

float calculateDominantFrequency() {
  // Calculate mean
  float mean = 0;
  for (int i = 0; i < FFT_SIZE; i++) {
    mean += gyroBuffer[i];
  }
  mean /= FFT_SIZE;
  
  // Count zero crossings
  int crossings = 0;
  for (int i = 1; i < FFT_SIZE; i++) {
    if ((gyroBuffer[i-1] < mean && gyroBuffer[i] >= mean) || 
        (gyroBuffer[i-1] >= mean && gyroBuffer[i] < mean)) {
      crossings++;
    }
  }
  
  // Calculate frequency (zero crossings / 2 = complete cycles)
  float frequency = (crossings / 2.0) * SAMPLE_RATE / FFT_SIZE;
  return frequency;
}

void readGPS() {
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    gpsData += c;
    
    // Parse NMEA sentence when complete
    if (c == '\n') {
      parseNMEA(gpsData);
      gpsData = "";
    }
  }
}

void parseNMEA(String sentence) {
  // Simple GPGGA parser for latitude and longitude
  if (sentence.startsWith("$GPGGA") || sentence.startsWith("$GNGGA")) {
    int commaCount = 0;
    String field = "";
    String lat = "", latDir = "", lon = "", lonDir = "";
    
    for (unsigned int i = 0; i < sentence.length(); i++) {
      if (sentence.charAt(i) == ',') {
        commaCount++;
        if (commaCount == 2) lat = field;
        if (commaCount == 3) latDir = field;
        if (commaCount == 4) lon = field;
        if (commaCount == 5) lonDir = field;
        field = "";
      } else {
        field += sentence.charAt(i);
      }
    }
    
    // Convert to decimal degrees
    if (lat.length() > 0 && lon.length() > 0) {
      latitude = convertToDecimal(lat, latDir);
      longitude = convertToDecimal(lon, lonDir);
      gpsValid = true;
    }
  }
}

double convertToDecimal(String coord, String dir) {
  if (coord.length() == 0) return 0.0;
  
  int dotIndex = coord.indexOf('.');
  if (dotIndex < 0) return 0.0;
  
  String degStr = coord.substring(0, dotIndex - 2);
  String minStr = coord.substring(dotIndex - 2);
  
  double degrees = degStr.toDouble();
  double minutes = minStr.toDouble();
  double decimal = degrees + (minutes / 60.0);
  
  if (dir == "S" || dir == "W") {
    decimal = -decimal;
  }
  
  return decimal;
}

void logDataToSerial(unsigned long timestamp, int16_t ax, int16_t ay, int16_t az, 
                     int16_t gx, int16_t gy, int16_t gz) {
  // CSV format: Timestamp,AccelX,AccelY,AccelZ,GyroX,GyroY,GyroZ,HeartRate,Latitude,Longitude,TremorDetected,TremorFrequency
  Serial.print(timestamp);
  Serial.print(",");
  Serial.print(ax);
  Serial.print(",");
  Serial.print(ay);
  Serial.print(",");
  Serial.print(az);
  Serial.print(",");
  Serial.print(gx);
  Serial.print(",");
  Serial.print(gy);
  Serial.print(",");
  Serial.print(gz);
  Serial.print(",");
  Serial.print(fingerDetected ? heartRate : 0);
  Serial.print(",");
  Serial.print(latitude, 6);
  Serial.print(",");
  Serial.print(longitude, 6);
  Serial.print(",");
  Serial.print(tremorDetected ? 1 : 0);
  Serial.print(",");
  Serial.println(dominantFrequency, 2);
}

void sendTremorAlert() {
  bluetooth.println("*** ALERT: TREMOR DETECTED ***");
  bluetooth.print("Frequency: ");
  bluetooth.print(dominantFrequency, 2);
  bluetooth.println(" Hz (Parkinson's range)");
  bluetooth.print("Tremor Count: ");
  bluetooth.println(tremorCount);
  
  if (gpsValid) {
    bluetooth.print("Location: ");
    bluetooth.print(latitude, 6);
    bluetooth.print(", ");
    bluetooth.println(longitude, 6);
  } else {
    bluetooth.println("Location: GPS signal not available");
  }
  
  bluetooth.print("Time: ");
  bluetooth.print(millis() / 1000);
  bluetooth.println(" seconds");
  bluetooth.println("==============================");
}

void sendHeartRateAlert(int hr) {
  bluetooth.println("*** ALERT: ABNORMAL HEART RATE ***");
  bluetooth.print("Heart Rate: ");
  bluetooth.print(hr);
  bluetooth.println(" BPM");
  
  if (hr < HR_MIN) {
    bluetooth.println("Status: BELOW NORMAL (Bradycardia)");
  } else if (hr > HR_MAX) {
    bluetooth.println("Status: ABOVE NORMAL (Tachycardia)");
  }
  
  if (gpsValid) {
    bluetooth.print("Location: ");
    bluetooth.print(latitude, 6);
    bluetooth.print(", ");
    bluetooth.println(longitude, 6);
  } else {
    bluetooth.println("Location: GPS signal not available");
  }
  
  bluetooth.print("Time: ");
  bluetooth.print(millis() / 1000);
  bluetooth.println(" seconds");
  bluetooth.println("==============================");
}