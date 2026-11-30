// =========================
// KY-040 (Rotary Encoder)
// =========================
#define ENC_CLK 2
#define ENC_DT  3
#define ENC_SW  4

// =========================
// 74HC595 (Shift Register)
// Q4-Q7 -> Menu LEDs
// Q0-Q3 -> Motor IN1, IN2, IN3, IN4
// =========================
#define DATA_PIN  12
#define CLOCK_PIN 13
#define LATCH_PIN A0

// =========================
// Motor PWM Pins
// =========================
#define PWMA 10 // Left Motor Speed
#define PWMB 11 // Right Motor Speed

int counter = 0;
int lastCLK;
byte motorState = 0; // Holds the upper 4 bits for Q0-Q3 motor direction

// =========================
// IR Array (32 IRs via MUX)
// =========================
#define MUX_S0  5
#define MUX_S1  6
#define MUX_S2  7
#define MUX_S3  8
#define MUX_S4  9
#define MUX_SIG A1

int irMin[32];
int irMax[32];

int baseSpeed = 60; // Default forward speed (0-255)

void setup() {
  Serial.begin(9600);

  // Encoder setup
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  // Motor PWM setup
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);

  // Shift register setup
  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  lastCLK = digitalRead(ENC_CLK);

  updateOutputs(); // Initialize LEDs and Motors to 0

  // IR MUX setup
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_S4, OUTPUT);
  pinMode(MUX_SIG, INPUT);

  for (int i = 0; i < 32; i++) {
    irMin[i] = 1023;
    irMax[i] = 0;
  }
  Serial.println("--- Initialization Done ---");
}

void loop() {
  // 1. Read Rotary Encoder Rotation
  readEncoderRotation();

  // 2. Read Rotary Encoder Button
  if (isEncoderButtonPressed()) {
    if (counter == 1) {
      printCalibrationData();
    } else {
      counter = 0;
      stopMotors();
      updateOutputs();
    }
  }

  // 3. Menu / Mode Selector
  switch (counter) {
    case 0:
      // Mode 0: Standby
      break;

    case 1:
      // Mode 1: Manual Calibration
      calibrateIR();
      break;

    case 2:
      // Mode 2: Standby & Print Digital Array
      printIRAsDigital();
      delay(200);
      break;

    default:
      stopMotors();
      break;
  }
}

// =========================
// Rotary Encoder Functions
// =========================
void readEncoderRotation() {
  int currentCLK = digitalRead(ENC_CLK);
  int currentDT = digitalRead(ENC_DT);

  if (currentCLK != lastCLK && currentCLK == 1) {
    if (currentDT != currentCLK) {
      counter--;
      if (counter < 0) counter = 15;
    } else {
      counter++;
      if (counter > 15) counter = 0;
    }

    stopMotors(); // Ensure motors don't run while switching modes
    updateOutputs();
  }
  lastCLK = currentCLK;
}

bool isEncoderButtonPressed() {
  if (digitalRead(ENC_SW) == LOW) {
    delay(50); // Debounce
    if (digitalRead(ENC_SW) == LOW) {
      while (digitalRead(ENC_SW) == LOW); // Wait until released
      delay(50);
      return true;
    }
  }
  return false;
}

// =========================
// Shift Register Manager (Motors + LEDs)
// =========================
void updateOutputs() {
  // Lower 4 bits (Q7-Q4) are the LED counter
  // Upper 4 bits (Q3-Q0) are the Motor direction states
  byte outData = motorState | (counter & 0x0F);

  digitalWrite(LATCH_PIN, LOW);
  // LSBFIRST sends bit 0 first (lands in Q7), up to bit 7 (lands in Q0)
  shiftOut(DATA_PIN, CLOCK_PIN, LSBFIRST, outData);
  digitalWrite(LATCH_PIN, HIGH);
}

// =========================
// Motor Control Helpers
// =========================
void stopMotors() {
  motorState = 0; // All direction bits to 0
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  updateOutputs();
}
void setMotors(int speedL, int speedR) {
  speedL = constrain(speedL, -maxSpeed, maxSpeed);
  speedR = constrain(speedR, -maxSpeed, maxSpeed);

  byte dirBits = 0;

  // Left Motor -> IN1 (Bit 7 -> Q0), IN2 (Bit 6 -> Q1)
  if (speedL > 0)      dirBits |= 0b01000000; // Forward
  else if (speedL < 0) dirBits |= 0b10000000; // Reverse

  // Right Motor -> IN3 (Bit 5 -> Q2), IN4 (Bit 4 -> Q3) [Inverted Fix]
  if (speedR > 0)      dirBits |= 0b00100000; // Forward
  else if (speedR < 0) dirBits |= 0b00010000; // Reverse

  if (dirBits != motorState) {
    motorState = dirBits;
    updateOutputs();
  }

  analogWrite(PWMA, abs(speedL));
  analogWrite(PWMB, abs(speedR));
}

// =========================
// Sensor Helpers
// =========================
int readIR(int channel) {
  digitalWrite(MUX_S0, (channel >> 0) & 1);
  digitalWrite(MUX_S1, (channel >> 1) & 1);
  digitalWrite(MUX_S2, (channel >> 2) & 1);
  digitalWrite(MUX_S3, (channel >> 3) & 1);
  digitalWrite(MUX_S4, (channel >> 4) & 1);
  delayMicroseconds(10);
  return analogRead(MUX_SIG);
}

int getDigitalIR(int channel) {
  int threshold = irMin[channel] + ((irMax[channel] - irMin[channel]) / 2);
  return (readIR(channel) > threshold) ? 1 : 0;
}

// =========================
// Calibration & Debugging
// =========================
void calibrateIR() {
  for (int i = 0; i < 32; i++) {
    int val = readIR(i);
    if (val < irMin[i]) irMin[i] = val;
    if (val > irMax[i]) irMax[i] = val;
  }
}

void printCalibrationData() {
  Serial.println("--- CALIBRATION RESULTS ---");
  for (int i = 0; i < 32; i++) {
    Serial.print("CH"); Serial.print(i);
    Serial.print(": Min="); Serial.print(irMin[i]);
    Serial.print("  Max="); Serial.println(irMax[i]);
  }
  Serial.println("---------------------------");
}

void printIRAsDigital() {
  Serial.println("--- CALIBRATION RESULTS DIGITAL ---");
  for (int i = 0; i < 32; i++) {
    int temp = getDigitalIR(i);

    Serial.print("CH"); Serial.print(i);
    Serial.print(" : "); Serial.print(temp); Serial.print(" ; ");

    if (i == 7 || i == 15 || i == 23 || i == 31) {
      Serial.println();
    }
  }
  Serial.println("---------------------------");
}