/*
 * N20 dual-motor encoder odometry publisher, ESP32 side.
 *
 * Streams "<micros_at_read>,<countM1>,<countM2>\n" over serial at a fixed
 * rate. Timestamp is taken at the exact moment the counts are read, on the
 * ESP32 itself, not on the host when the line arrives. Serial + OS jitter
 * on the host side would otherwise corrupt the delta-t used for velocity,
 * silently, without any error, which your own project notes already flag
 * as the failure mode that quietly wrecks EKF fusion later.
 *
 * WIRING: same as the encoder bench test, unchanged.
 *   Motor A (M1): yellow -> GPIO34, green -> GPIO35
 *   Motor B (M2): yellow -> GPIO36 (labeled "VP"), green -> GPIO39 (labeled "VN")
 *   Both motors: black -> 3V3, blue -> GND
 *
 * Encoder math: 14 counts/rev at the motor shaft, x4 quadrature decoding,
 * x100 gear ratio = 5600 counts per output-shaft revolution. This constant
 * lives on the host side (wheel_odometry_node.py), not here, the ESP32
 * only sends raw counts.
 */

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
  uint8_t a = digitalRead(A_PIN_M1);
  uint8_t b = digitalRead(B_PIN_M1);
  uint8_t currentState = (a << 1) | b;
  uint8_t index = (lastStateM1 << 2) | currentState;
  countM1 += QEM[index];
  lastStateM1 = currentState;
}

void IRAM_ATTR updateM2() {
  uint8_t a = digitalRead(A_PIN_M2);
  uint8_t b = digitalRead(B_PIN_M2);
  uint8_t currentState = (a << 1) | b;
  uint8_t index = (lastStateM2 << 2) | currentState;
  countM2 += QEM[index];
  lastStateM2 = currentState;
}

const unsigned long PUBLISH_INTERVAL_MS = 20;  // 50 Hz
unsigned long lastPublish = 0;

void setup() {
  Serial.begin(115200);
  delay(500);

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
}

void loop() {
  unsigned long now = millis();
  if (now - lastPublish >= PUBLISH_INTERVAL_MS) {
    lastPublish = now;

    unsigned long t_us = micros();

    // Brief interrupt guard so both counts reflect the same instant,
    // rather than one motor's count updating mid-read relative to the other.
    noInterrupts();
    long c1 = countM1;
    long c2 = countM2;
    interrupts();

    Serial.print(t_us);
    Serial.print(',');
    Serial.print(c1);
    Serial.print(',');
    Serial.println(c2);
  }
}
