/*
 * N20 magnetic encoder bench test, both motors, full quadrature decoding.
 *
 * WIRING (per motor, encoder side only, do NOT connect red/white motor
 * power leads for this test, spinning the shaft by hand doesn't need them):
 *
 *   black  -> ESP32 3V3   (encoder power, 3-5V per Adafruit's spec)
 *   blue   -> ESP32 GND   (encoder ground)
 *   yellow -> channel A   (see pin defines below)
 *   green  -> channel B
 *
 * Motor A (first N20): yellow -> GPIO34, green -> GPIO35
 * Motor B (second N20): yellow -> GPIO36, green -> GPIO39
 *
 * These four pins are input-only ADC1 pins on the ESP32-DevKitC-32D,
 * chosen specifically to avoid clashing with your existing I2C (D21/D22)
 * and TB6612FNG wiring (D2/D4/D5/D18/D19/D23).
 *
 * Encoder is 14 counts/rev at the motor shaft, before the 1:100 gearbox.
 * With 4x quadrature decoding that's 14 * 4 = 56 counts per motor-shaft
 * revolution, or 56 * 100 = 5600 counts per output-shaft revolution.
 *
 * Expected behavior when you spin a shaft by hand: countA or countB
 * increases for one direction, decreases for the other, and stays at
 * zero (or returns to a stable value) when not moving, no drift.
 */

#define A_PIN_M1 34
#define B_PIN_M1 35
#define A_PIN_M2 36
#define B_PIN_M2 39

volatile long countM1 = 0;
volatile long countM2 = 0;
volatile uint8_t lastStateM1 = 0;
volatile uint8_t lastStateM2 = 0;

// Standard quadrature decode lookup table.
// Index = (previous 2-bit state << 2) | (current 2-bit state).
// Value = +1, -1, or 0 (0 means either no change or an invalid/skipped
// transition, e.g. from noise, both are just ignored safely).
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

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(A_PIN_M1, INPUT);
  pinMode(B_PIN_M1, INPUT);
  pinMode(A_PIN_M2, INPUT);
  pinMode(B_PIN_M2, INPUT);

  // Seed the initial state so the first interrupt has a valid "previous" state
  lastStateM1 = (digitalRead(A_PIN_M1) << 1) | digitalRead(B_PIN_M1);
  lastStateM2 = (digitalRead(A_PIN_M2) << 1) | digitalRead(B_PIN_M2);

  attachInterrupt(digitalPinToInterrupt(A_PIN_M1), updateM1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(B_PIN_M1), updateM1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(A_PIN_M2), updateM2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(B_PIN_M2), updateM2, CHANGE);

  Serial.println("Encoder bench test ready. Spin each shaft by hand.");
  Serial.println("Expect ~5600 counts per full output-shaft revolution (1:100 gearbox).");
}

unsigned long lastPrint = 0;
long lastCountM1 = 0;
long lastCountM2 = 0;

void loop() {
  unsigned long now = millis();
  if (now - lastPrint >= 200) {
    long c1 = countM1;  // snapshot volatile values
    long c2 = countM2;

    long deltaM1 = c1 - lastCountM1;
    long deltaM2 = c2 - lastCountM2;

    Serial.print("M1 count: ");
    Serial.print(c1);
    Serial.print("  (delta ");
    Serial.print(deltaM1);
    Serial.print(")   M2 count: ");
    Serial.print(c2);
    Serial.print("  (delta ");
    Serial.print(deltaM2);
    Serial.println(")");

    lastCountM1 = c1;
    lastCountM2 = c2;
    lastPrint = now;
  }
}
