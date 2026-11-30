// =========================
// TB6612FNG
// =========================

// Motor A speed
#define PWMA 10

// Motor B speed
#define PWMB 11


// =========================
// 74HC595
// =========================

#define DATA_PIN  12
#define CLOCK_PIN 13
#define LATCH_PIN A0


// Motor direction bits
#define AIN1_BIT 0   // Q0
#define AIN2_BIT 1   // Q1
#define BIN1_BIT 2   // Q2
#define BIN2_BIT 3   // Q3


byte motorState = 0;


// =========================
// Setup
// =========================

void setup() {

  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);

  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  // Initially stopped
  stopMotors();

  delay(2000);
}


// =========================
// Main Test
// =========================

void loop() {

  // -------------------------
  // Forward
  // -------------------------
  forward();

  delay(2000);

  stopMotors();

  delay(1000);


  // -------------------------
  // Reverse
  // -------------------------
  reverse();

  delay(2000);

  stopMotors();

  delay(1000);


  // -------------------------
  // Turn Left
  // -------------------------
  turnLeft();

  delay(1500);

  stopMotors();

  delay(1000);


  // -------------------------
  // Turn Right
  // -------------------------
  turnRight();

  delay(1500);

  stopMotors();

  delay(2000);
}


// =========================
// Forward
// =========================

void forward() {

  // Motor A forward
  bitWrite(motorState, AIN1_BIT, HIGH);
  bitWrite(motorState, AIN2_BIT, LOW);

  // Motor B forward
  bitWrite(motorState, BIN1_BIT, HIGH);
  bitWrite(motorState, BIN2_BIT, LOW);

  update595();

  analogWrite(PWMA, 255);
  analogWrite(PWMB, 255);
}


// =========================
// Reverse
// =========================

void reverse() {

  // Motor A reverse
  bitWrite(motorState, AIN1_BIT, LOW);
  bitWrite(motorState, AIN2_BIT, HIGH);

  // Motor B reverse
  bitWrite(motorState, BIN1_BIT, LOW);
  bitWrite(motorState, BIN2_BIT, HIGH);

  update595();

  analogWrite(PWMA, 255);
  analogWrite(PWMB, 255);
}


// =========================
// Turn Left
// =========================

void turnLeft() {

  // Motor A reverse
  bitWrite(motorState, AIN1_BIT, LOW);
  bitWrite(motorState, AIN2_BIT, HIGH);

  // Motor B forward
  bitWrite(motorState, BIN1_BIT, HIGH);
  bitWrite(motorState, BIN2_BIT, LOW);

  update595();

  analogWrite(PWMA, 255);
  analogWrite(PWMB, 255);
}


// =========================
// Turn Right
// =========================

void turnRight() {

  // Motor A forward
  bitWrite(motorState, AIN1_BIT, HIGH);
  bitWrite(motorState, AIN2_BIT, LOW);

  // Motor B reverse
  bitWrite(motorState, BIN1_BIT, LOW);
  bitWrite(motorState, BIN2_BIT, HIGH);

  update595();

  analogWrite(PWMA, 255);
  analogWrite(PWMB, 255);
}


// =========================
// Stop Motors
// =========================

void stopMotors() {

  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  // Both motor direction inputs LOW
  bitWrite(motorState, AIN1_BIT, LOW);
  bitWrite(motorState, AIN2_BIT, LOW);
  bitWrite(motorState, BIN1_BIT, LOW);
  bitWrite(motorState, BIN2_BIT, LOW);

  update595();
}


// =========================
// Update 74HC595
// =========================

void update595() {

  digitalWrite(LATCH_PIN, LOW);

  // Q0-Q3 = motor control
  // Q4-Q7 = LEDs (kept OFF during this test)
  shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, motorState);

  digitalWrite(LATCH_PIN, HIGH);
}