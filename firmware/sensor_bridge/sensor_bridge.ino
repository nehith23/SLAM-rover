/*
 * ESP32 sensor bridge: N20 quadrature encoders + MPU6050 over one serial link.
 *
 * Replaces encoder_odometry_publisher.ino. Only one process on the host can
 * own /dev/ttyUSB0, so encoders and IMU share one stream and one host node
 * (rover_bridge/esp32_bridge_node.py).
 *
 * PROTOCOL (ASCII lines, 921600 baud, NMEA style XOR checksum):
 *   $E,<t_us>,<countM1>,<countM2>*HH                       encoders, 50 Hz
 *   $I,<t_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<temp>*HH      IMU raw int16, 200 Hz
 *   $S,<t_us>,<text>*HH                                     status, boot + 1 Hz
 * HH = XOR of every char between '$' and '*', as two uppercase hex digits.
 * t_us = micros() captured on the ESP32 at read time (32 bit, wraps ~71.6 min).
 *
 * Why 921600: IMU lines are ~50 bytes at 200 Hz = ~10 kB/s, which alone
 * saturates 115200 baud (~11.5 kB/s). The DevKitC's USB-UART bridge handles
 * 921600. If you see checksum errors climb, drop both sides to 460800.
 *
 * IMU TIMING: no INT pin wired yet, so the loop polls the MPU6050's
 * data-ready flag (INT_STATUS bit 0) and stamps the moment the flag is seen.
 * Stamp error is about one poll period (~150 us), much better than reading
 * on a free-running 5 ms timer (up to 5 ms error). The DLPF adds a fixed
 * ~4.8 ms group delay (datasheet register 26, DLPF_CFG=3); the host node
 * subtracts it.
 *
 * WIRING: unchanged from Phase 1.
 *   MPU6050: SDA -> GPIO21, SCL -> GPIO22, VCC -> 3V3, GND -> GND (addr 0x68)
 *   Motor A (M1): yellow -> GPIO34, green -> GPIO35
 *   Motor B (M2): yellow -> GPIO36 (VP), green -> GPIO39 (VN)
 *   Encoders: black -> 3V3, blue -> GND
 */

#include <Wire.h>

// ---------------- Encoders (unchanged logic from Phase 1) ----------------
#define A_PIN_M1 34
#define B_PIN_M1 35
#define A_PIN_M2 36
#define B_PIN_M2 39

volatile long countM1 = 0;
volatile long countM2 = 0;
volatile uint8_t lastStateM1 = 0;
volatile uint8_t lastStateM2 = 0;

const int8_t QEM[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR updateM1() {
  uint8_t s = (digitalRead(A_PIN_M1) << 1) | digitalRead(B_PIN_M1);
  countM1 = countM1 + QEM[(lastStateM1 << 2) | s];
  lastStateM1 = s;
}

void IRAM_ATTR updateM2() {
  uint8_t s = (digitalRead(A_PIN_M2) << 1) | digitalRead(B_PIN_M2);
  countM2 = countM2 + QEM[(lastStateM2 << 2) | s];
  lastStateM2 = s;
}

// ---------------- MPU6050 ----------------
#define I2C_SDA 21
#define I2C_SCL 22
#define I2C_HZ 400000

const uint8_t MPU_ADDR = 0x68;
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_INT_ENABLE   = 0x38;
const uint8_t REG_INT_STATUS   = 0x3A;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;

// Settings. If you change ranges, change accel_range_g / gyro_range_dps in
// the host node config to match, or every reading is scaled wrong.
const uint8_t SMPLRT_DIV_VAL   = 4;     // 1 kHz / (1 + 4) = 200 Hz (gyro rate is 1 kHz when DLPF on)
const uint8_t DLPF_CFG_VAL     = 3;     // accel 44 Hz / gyro 42 Hz bandwidth, ~4.8 ms delay
const uint8_t GYRO_FS_VAL      = 0x08;  // FS_SEL=1, +-500 dps, 65.5 LSB/(deg/s)
const uint8_t ACCEL_FS_VAL     = 0x08;  // AFS_SEL=1, +-4 g, 8192 LSB/g

bool imuOk = false;
uint32_t imuErrors = 0;          // I2C failures since boot
uint32_t imuConsecutiveErr = 0;
uint32_t imuSamples = 0;         // samples sent in the current status window
const uint32_t IMU_REINIT_AFTER = 20;   // consecutive failures before re-init
unsigned long lastImuInitAttemptMs = 0;

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom(MPU_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// ---------------- Serial output ----------------
char lineBuf[128];

void sendFramed(const char *payload) {
  uint8_t cs = 0;
  for (const char *p = payload; *p; p++) cs ^= (uint8_t)*p;
  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X\n", cs);
  Serial.write('$');
  Serial.write((const uint8_t *)payload, strlen(payload));
  Serial.write((const uint8_t *)tail, strlen(tail));
}

void sendStatus(const char *text) {
  char payload[110];
  snprintf(payload, sizeof(payload), "S,%lu,%s", (unsigned long)micros(), text);
  sendFramed(payload);
}

bool initImu() {
  lastImuInitAttemptMs = millis();
  uint8_t who = 0;
  if (!mpuRead(REG_WHO_AM_I, &who, 1)) {
    sendStatus("imu_init_fail no_ack_at_0x68");
    return false;
  }
  // Genuine MPU6050 returns 0x68. Many GY-521 clones return 0x70, 0x72 or
  // 0x98 and still use the same register map, so warn instead of refusing.
  char msg[48];
  snprintf(msg, sizeof(msg), "imu_who_am_i 0x%02X%s", who, who == 0x68 ? "" : " (clone?)");
  sendStatus(msg);

  bool ok = true;
  ok &= mpuWrite(REG_PWR_MGMT_1, 0x80);  // device reset
  delay(100);
  ok &= mpuWrite(REG_PWR_MGMT_1, 0x01);  // wake, clock = PLL with X gyro (more stable than internal 8 MHz)
  delay(10);
  ok &= mpuWrite(REG_SMPLRT_DIV, SMPLRT_DIV_VAL);
  ok &= mpuWrite(REG_CONFIG, DLPF_CFG_VAL);
  ok &= mpuWrite(REG_GYRO_CONFIG, GYRO_FS_VAL);
  ok &= mpuWrite(REG_ACCEL_CONFIG, ACCEL_FS_VAL);
  ok &= mpuWrite(REG_INT_ENABLE, 0x01);  // DATA_RDY_EN, sets INT_STATUS bit 0
  delay(50);                             // let the PLL and filters settle

  // Read back the config to catch a silent write failure.
  uint8_t cfg[4] = {0};
  if (ok && mpuRead(REG_SMPLRT_DIV, cfg, 4)) {
    ok = cfg[0] == SMPLRT_DIV_VAL && (cfg[1] & 0x07) == DLPF_CFG_VAL &&
         (cfg[2] & 0x18) == GYRO_FS_VAL && (cfg[3] & 0x18) == ACCEL_FS_VAL;
  } else {
    ok = false;
  }
  sendStatus(ok ? "imu_init_ok 200Hz dlpf3 500dps 4g" : "imu_init_fail config_readback");
  imuConsecutiveErr = 0;
  return ok;
}

// Returns true if a sample was read and sent.
bool pollImu() {
  unsigned long t_poll = micros();
  uint8_t status = 0;
  if (!mpuRead(REG_INT_STATUS, &status, 1)) {
    imuErrors++;
    imuConsecutiveErr++;
    return false;
  }
  if (!(status & 0x01)) return false;   // no new sample yet

  uint8_t raw[14];
  if (!mpuRead(REG_ACCEL_XOUT_H, raw, 14)) {
    imuErrors++;
    imuConsecutiveErr++;
    return false;
  }
  imuConsecutiveErr = 0;

  int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
  int16_t tp = (int16_t)((raw[6] << 8) | raw[7]);
  int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
  int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

  snprintf(lineBuf, sizeof(lineBuf), "I,%lu,%d,%d,%d,%d,%d,%d,%d",
           (unsigned long)t_poll, ax, ay, az, gx, gy, gz, tp);
  sendFramed(lineBuf);
  imuSamples++;
  return true;
}

// ---------------- Main ----------------
const unsigned long ENC_INTERVAL_US = 20000;     // 50 Hz
const unsigned long STATUS_INTERVAL_MS = 1000;
unsigned long lastEncUs = 0;
unsigned long lastStatusMs = 0;

void setup() {
  // Must be set before begin(). Without a TX ring buffer every print blocks
  // until the 128 byte hardware FIFO drains, which stalls IMU polling.
  Serial.setTxBufferSize(2048);
  Serial.begin(921600);
  delay(200);

  pinMode(A_PIN_M1, INPUT);
  pinMode(B_PIN_M1, INPUT);
  pinMode(A_PIN_M2, INPUT);
  pinMode(B_PIN_M2, INPUT);
  lastStateM1 = (digitalRead(A_PIN_M1) << 1) | digitalRead(B_PIN_M1);
  lastStateM2 = (digitalRead(A_PIN_M2) << 1) | digitalRead(B_PIN_M2);
  attachInterrupt(digitalPinToInterrupt(A_PIN_M1), updateM1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(B_PIN_M1), updateM1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(A_PIN_M2), updateM2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(B_PIN_M2), updateM2, CHANGE);

  Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
  Wire.setTimeOut(5);   // ms; a stuck bus must not freeze encoder output

  sendStatus("boot sensor_bridge v1");
  imuOk = initImu();
  lastEncUs = micros();
}

void loop() {
  unsigned long nowUs = micros();

  // Encoders first: their timing matters for wheel velocity.
  if (nowUs - lastEncUs >= ENC_INTERVAL_US) {
    lastEncUs += ENC_INTERVAL_US;
    if (nowUs - lastEncUs > ENC_INTERVAL_US) lastEncUs = nowUs;  // fell behind, resync

    unsigned long t_us = micros();
    noInterrupts();
    long c1 = countM1;
    long c2 = countM2;
    interrupts();
    snprintf(lineBuf, sizeof(lineBuf), "E,%lu,%ld,%ld", (unsigned long)t_us, c1, c2);
    sendFramed(lineBuf);
  }

  if (imuOk) {
    pollImu();
    if (imuConsecutiveErr >= IMU_REINIT_AFTER) {
      sendStatus("imu_lost reinit");
      imuOk = initImu();
    }
  } else if (millis() - lastImuInitAttemptMs > 2000) {
    imuOk = initImu();   // keep retrying; encoders keep streaming meanwhile
  }

  if (millis() - lastStatusMs >= STATUS_INTERVAL_MS) {
    lastStatusMs = millis();
    char msg[64];
    snprintf(msg, sizeof(msg), "stat imu_ok=%d imu_hz=%lu i2c_err=%lu",
             imuOk ? 1 : 0, (unsigned long)imuSamples, (unsigned long)imuErrors);
    sendStatus(msg);
    imuSamples = 0;
  }
}
