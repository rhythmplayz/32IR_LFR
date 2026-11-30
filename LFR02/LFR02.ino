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

// =========================
// Adaptive PID Variables
// =========================
float Kp_base = 2.0;    // Base proportional gain for straightaways
float Kp_adapt = 0.15;  // Added gain per unit of error for curves
float Kd_base = 10.0;   // Base derivative gain
float Kd_adapt = 0.5;   // Added derivative per unit of error
float Ki = 0.01;        // Integral gain

float integral = 0;
float lastError = 0;
float lastKnownError = 0;

int baseSpeed = 60;    // Default forward speed (0-255)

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
  // =========================
  // 1. READ ROTARY ENCODER
  // =========================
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
    
    // Reset PID constraints when mode changes
    integral = 0;
    lastError = 0;
    stopMotors(); // Ensure motors don't run while switching modes
    updateOutputs(); 
  }
  lastCLK = currentCLK;

  // =========================
  // 2. ENCODER BUTTON ACTION
  // =========================
  if (digitalRead(ENC_SW) == LOW) {
    delay(50); // Debounce
    if (digitalRead(ENC_SW) == LOW) {
      if (counter == 1) {
        printCalibrationData();
      } else {
        counter = 0;
        stopMotors();
        updateOutputs();
      }
      while(digitalRead(ENC_SW) == LOW); 
      delay(50);
    }
  }

  // =========================
  // 3. MENU / MODE SELECTOR
  // =========================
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
      
    case 3:
      // Mode 3: Line Follow (Right Priority)
      adaptivePID(3);
      break;

    case 4:
      // Mode 4: Line Follow (Left Priority)
      adaptivePID(4);
      break;

    default:
      stopMotors();
      break;
  }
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
// Motor Control Helper
// =========================
void stopMotors() {
  motorState = 0; // All direction bits to 0
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  updateOutputs();
}

// =========================
// Motor Control Helper
// =========================
void setMotors(int speedL, int speedR) {
  byte dirBits = 0;
  
  // Left Motor -> IN1 (Bit 7 -> Q0), IN2 (Bit 6 -> Q1)
  // Flipped logic: Now IN1 is LOW, IN2 is HIGH for forward
  if (speedL > 0) dirBits |= 0b01000000;      // Forward 
  else if (speedL < 0) dirBits |= 0b10000000; // Reverse

  // Right Motor -> IN3 (Bit 5 -> Q2), IN4 (Bit 4 -> Q3)
  // Flipped logic: Now IN3 is LOW, IN4 is HIGH for forward
  if (speedR > 0) dirBits |= 0b00010000;      // Forward
  else if (speedR < 0) dirBits |= 0b00100000; // Reverse

  motorState = dirBits;
  updateOutputs();

  // Constrain PWM to 0-255
  analogWrite(PWMA, constrain(abs(speedL), 0, 255));
  analogWrite(PWMB, constrain(abs(speedR), 0, 255));
}

// =========================
// Sensor & Adaptive PID Logic
// =========================
int readIR(int channel) {
  digitalWrite(MUX_S0, (channel>>0)&1);
  digitalWrite(MUX_S1, (channel>>1)&1);
  digitalWrite(MUX_S2, (channel>>2)&1);
  digitalWrite(MUX_S3, (channel>>3)&1);
  digitalWrite(MUX_S4, (channel>>4)&1);
  delayMicroseconds(10);
  return analogRead(MUX_SIG);
}

int getDigitalIR(int channel) {
  int threshold = irMin[channel] + ((irMax[channel] - irMin[channel]) / 2);
  return (readIR(channel) > threshold) ? 1 : 0;
}

bool readSensorsAdaptive(float &error, int priorityMode) {
  // Check Wing Clusters for Intersections/Priority[cite: 1]
  bool leftWingHit = false;
  bool rightWingHit = false;
  for (int i = 20; i <= 23; i++) { if(getDigitalIR(i)) leftWingHit = true; } // Front left wing[cite: 1]
  for (int i = 16; i <= 19; i++) { if(getDigitalIR(i)) rightWingHit = true; } // Front right wing[cite: 1]

  if (priorityMode == 4 && leftWingHit) {
    error = -70; // Force hard left turn
    lastKnownError = error;
    return true;
  }
  if (priorityMode == 3 && rightWingHit) {
    error = 70; // Force hard right turn
    lastKnownError = error;
    return true;
  }

  // Read primary front cluster (24-31)[cite: 1]
  float sum = 0; 
  int count = 0;
  
  // Assigning physical weights (31 is left, 24 is right)
  int weights[8] = {-35, -25, -15, -5, 5, 15, 25, 35};
  
  for (int i = 24; i <= 31; i++) {
    if (getDigitalIR(i)) {
      sum += weights[31 - i]; 
      count++;
    }
  }

  if (count > 0) {
    error = sum / count;
    lastKnownError = error;
    return true;
  }
  return false; // Line lost
}

void adaptivePID(int priorityMode) {
  float error;
  
  if (!readSensorsAdaptive(error, priorityMode)) {
    // Line lost: Use rear clusters (0-7) to find the lost line while reversing for a 3-point turn[cite: 1]
    bool rearHit = false;
    for (int i = 0; i <= 7; i++) {
      if (getDigitalIR(i)) rearHit = true; // Rear cluster[cite: 1]
    }

    if (rearHit) {
      // Rear cluster found the line. Pivot back toward it[cite: 1]
      int spinSpeed = baseSpeed * 0.8;
      if (lastKnownError < 0) setMotors(-spinSpeed, spinSpeed);
      else setMotors(spinSpeed, -spinSpeed);
    } else {
      // Move backward to re-acquire line under rear sensors
      setMotors(-baseSpeed * 0.6, -baseSpeed * 0.6);
    }
    return;
  }

  // Adaptive PID Math: Increase Kp and Kd dynamically if error is large
  float dynamicKp = Kp_base + (abs(error) * Kp_adapt);
  float dynamicKd = Kd_base + (abs(error) * Kd_adapt);

  integral += error;
  integral = constrain(integral, -200, 200); 
  
  float derivative = error - lastError;
  float correction = (dynamicKp * error) + (Ki * integral) + (dynamicKd * derivative);
  lastError = error;

  // Modulate base speed: Slow down slightly on heavy curves
  int currentBase = baseSpeed - (abs(error) * 0.5);
  currentBase = constrain(currentBase, 50, 255);

  int speedL = currentBase + correction;
  int speedR = currentBase - correction;

  setMotors(speedL, speedR);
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

void printIRAsDigital(){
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