/* MPU6050 bypass reader for clone chips (WHO_AM_I != 0x68)
   - Forces wake + sensible config
   - Reads raw accel, gyro, temp
   - Prints scaled values: g, deg/s, degC
   - Try AD0 = GND (0x68) or AD0 = 3.3V (0x69) if needed
*/

#include <Wire.h>

#define ADDR 0x68   // change to 0x69 if AD0 pulled HIGH

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(ADDR, len);
  if (Wire.available() < len) return false;
  for (uint8_t i = 0; i < len; ++i) buf[i] = Wire.read();
  return true;
}

void setupMPU() {
  // Soft reset
  writeReg(0x6B, 0x80);
  delay(100);
  // Wake up, set clock source to PLL (if available), clear sleep
  writeReg(0x6B, 0x01); // try 0x00 or 0x01 if unstable
  delay(50);

  // Disable I2C bypass / set configurations
  // Gyro FS = 0 => ±250 dps (reg 0x1B)
  writeReg(0x1B, 0x00);
  // Accel FS = 0 => ±2g (reg 0x1C)
  writeReg(0x1C, 0x00);
  // Set sample rate divider (SMPLRT_DIV) to get ~1k/(1+div) Hz (reg 0x19)
  writeReg(0x19, 0x07); // ~125 Hz
  // Configure DLPF (reg 0x1A), set to 42Hz
  writeReg(0x1A, 0x03);

  delay(10);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(200);
  Serial.println("MPU6050 clone bypass reader starting...");

  setupMPU();

  // Quick test read
  uint8_t test;
  if (readBytes(0x75, &test, 1)) {
    Serial.print("WHO_AM_I (read) = 0x"); Serial.println(test, HEX);
  } else {
    Serial.println("WHO_AM_I read failed (ignored) — continuing anyway.");
  }

  delay(200);
}

void loop() {
  uint8_t buf[14];
  if (!readBytes(0x3B, buf, 14)) {
    Serial.println("Read failed — check wiring/power/pull-ups.");
    delay(300);
    return;
  }

  int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
  int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
  int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
  int16_t tempRaw = (int16_t)((buf[6] << 8) | buf[7]);
  int16_t gx = (int16_t)((buf[8] << 8) | buf[9]);
  int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
  int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);

  // Scale conversion (matches FS settings above)
  const float A_SCALE = 16384.0; // ±2g
  const float G_SCALE = 131.0;   // ±250 dps
  float ax_g = ax / A_SCALE;
  float ay_g = ay / A_SCALE;
  float az_g = az / A_SCALE;
  float gx_dps = gx / G_SCALE;
  float gy_dps = gy / G_SCALE;
  float gz_dps = gz / G_SCALE;
  float tempC = (tempRaw / 340.0) + 36.53;

  Serial.print("A(g): "); Serial.print(ax_g, 3);
  Serial.print(", "); Serial.print(ay_g, 3);
  Serial.print(", "); Serial.print(az_g, 3);
  Serial.print("  | G(dps): "); Serial.print(gx_dps, 2);
  Serial.print(", "); Serial.print(gy_dps, 2);
  Serial.print(", "); Serial.print(gz_dps, 2);
  Serial.print("  | T(C): "); Serial.println(tempC, 2);

  delay(100);
}
