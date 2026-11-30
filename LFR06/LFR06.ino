// =========================================================================
// 32-IR Hybrid Line Follower (Arduino Nano)
// - Front (31..24) & Rear (7..0): QTR-8RC (fixed-window charge & sample)
// - X-Matrix (23..8):             QRE1113 (direct analog read + polarity)
// - Handles: Straight, S, L, T, +, 135° Acute, Dashes, Dead-End 180°, B/W
// - Menu:    KY-040 Rotary Encoder (Button Start/Stop)
// - Outputs: 74HC595 (Q0-Q3 Motors, Q4-Q7 Menu LEDs)
// =========================================================================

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

// =========================
// IR Array (32 IRs via MUX)
// =========================
#define MUX_S0  5  // PD5
#define MUX_S1  6  // PD6
#define MUX_S2  7  // PD7
#define MUX_S3  8  // PB0
#define MUX_S4  9  // PB1
#define MUX_SIG A1 // PC1

// Set to 1 if black surface reads HIGHER than white, 0 if lower
#define LINE_HIGH_IS_DARK 1

// Fixed discharge window (us) for QTR-8RC channels (0..7, 24..31).
const uint16_t QTR_DISCHARGE_US = 180;
const int      MIN_VALID_SPAN   = 120; // Min (Max - Min) span to trust a sensor

// =========================
// Menu & Run Control
// =========================
int  counter    = 0;
int  lastCLK    = 0;
byte motorState = 0;
bool isRunning  = false;

// =========================
// Calibration & Sensor Buffers
// =========================
int     irMin[32];
int     irMax[32];
int     irThresh[32];
bool    sensorValid[32];
uint8_t rawDark[32]; // 1 = dark surface, 0 = white surface
uint8_t s[32];       // 1 = ON LINE (polarity-normalized), 0 = background

// Zone-based polarity tracking (driven strictly by QRE1113s: 16..23 & 8..15)
bool    frontInverted    = false;
bool    rearInverted     = false;
uint8_t frontInvDebounce = 0;
uint8_t rearInvDebounce  = 0;
const uint8_t INV_DEBOUNCE_FRAMES = 3;

// =========================
// Speed & PID Tuning Parameters (Controlled Speed, Zero Overshoot)
// =========================
int baseSpeed     = 100; // Straight-line cruising speed (0-255)
int maxSpeed      = 165; // Outer-wheel ceiling during sharp carving
int minSpeed      = 65;  // Minimum forward speed on tight S-curves
int checkSpeed    = 75;  // Speed while verifying T vs +
int alignSpeed    = 75;  // Speed while bringing crossbar to rear axle
int backupSpeed   = 75;  // Reverse speed when returning to a dead-end line
int dashSpeed     = 85;  // Speed while bridging a dash gap
int turnSpeed     = 125; // Fast seek pivot speed (90°, 135°, 180°)
int slowTurnSpeed = 65;  // Deceleration speed once leading edge spots the line
int brakeTorque   = 95;  // Active counter-spin brake PWM when line locks

// High-damping anti-overshoot PD + gentle heading gains
float Kp     = 2.3;  // Front lateral error gain
float Kd     = 18.0; // Strong filtered derivative damping
float Ktheta = 0.12; // Gentle rear-bar heading term
float Kv     = 1.0;  // Dynamic slowdown factor on curves

// Timing thresholds (ms)
const unsigned long T_PLUS_MIN_MS       = 45;   // Min advance before testing T vs +
const unsigned long T_PLUS_MAX_MS       = 165;  // Failsafe max advance time
const unsigned long ALIGN_AXLE_MAX_MS   = 180;  // Max advance to put crossbar on wheels
const unsigned long IGNORE_CROSS_MS     = 115;  // Ignore wings after confirming '+' straight
const unsigned long BRANCH_MEMORY_MS    = 500;  // Long memory window for 135° acute turns
const unsigned long SETTLE_STOP_MS      = 15;   // Brief neutral stop before pivoting
const unsigned long PIVOT_CLEAR_MS      = 95;   // Min blind spin to clear starting crossbar
const unsigned long PIVOT_BRAKE_MS      = 25;   // Active counter-spin brake pulse on lock
const unsigned long MAX_PIVOT_MS        = 1500; // Timeout (sized for 135° & 180° turns)
const unsigned long DASH_GAP_CONFIRM_MS = 170;  // All-32-blank time before declaring dead-end
const unsigned long MAX_DASH_MS         = 750;  // Overall dash-bridge failsafe
const unsigned long BACKUP_MAX_MS       = 650;  // Max reverse search time at dead-end
const unsigned long ENDPOINT_SETTLE_MS  = 45;   // Extra reverse time to put axle on line tip

// Sensor weights (Negative = Left, Positive = Right)
const int8_t barWeights[8] = {-35, -25, -15, -5, 5, 15, 25, 35};

// =========================
// FSM Constants & State Variables
// =========================
const uint8_t PRIO_STRAIGHT = 0;
const uint8_t PRIO_LEFT     = 1;
const uint8_t PRIO_RIGHT    = 2;

const int8_t DIR_NONE  =  0;
const int8_t DIR_LEFT  = -1;
const int8_t DIR_RIGHT =  1;

const uint8_t STATE_FOLLOW          = 0;
const uint8_t STATE_CHECK_T_PLUS    = 1;
const uint8_t STATE_IGNORE_CROSS    = 2;
const uint8_t STATE_DASH_BRIDGE     = 3;
const uint8_t STATE_ENDPOINT_BACKUP = 4;
const uint8_t STATE_ALIGN_AXLE      = 5;
const uint8_t STATE_PIVOT           = 6;

uint8_t       state             = STATE_FOLLOW;
int8_t        lastBranchDir     = DIR_NONE;
bool          lastBranchIsAcute = false;
int8_t        pivotDir          = DIR_NONE;
uint8_t       pivotPhase        = 0; // 0:Clear, 1:FastSeek, 2:SlowLock, 3:CounterBrake
uint8_t       endpointPhase     = 0; // 0:ReverseToLine, 1:SettleAxle
unsigned long lastBranchTime    = 0;
unsigned long stateTimer        = 0;
unsigned long subTimer          = 0;
unsigned long allBlankStart     = 0;

float lastFrontError = 0.0;
float filteredDeriv  = 0.0;
float lastCleanError = 0.0;

// =========================
// Setup
// =========================
void setup() {
  Serial.begin(9600);

  // Speed up ATmega328P ADC: Prescaler 32 (500 kHz -> ~30 us per analogRead)
  ADCSRA = (ADCSRA & 0xF8) | 0x05;

  // Encoder setup
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT,  INPUT_PULLUP);
  pinMode(ENC_SW,  INPUT_PULLUP);

  // Motor PWM setup
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);

  // Shift register setup
  pinMode(DATA_PIN,  OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  lastCLK = digitalRead(ENC_CLK);
  updateOutputs();

  // IR MUX setup
  pinMode(MUX_S0,  OUTPUT);
  pinMode(MUX_S1,  OUTPUT);
  pinMode(MUX_S2,  OUTPUT);
  pinMode(MUX_S3,  OUTPUT);
  pinMode(MUX_S4,  OUTPUT);
  pinMode(MUX_SIG, INPUT);

  for (int i = 0; i < 32; i++) {
    irMin[i]       = 1023;
    irMax[i]       = 0;
    irThresh[i]    = 512;
    sensorValid[i] = true;
  }

  Serial.println(F("--- Init Done | Select Mode & Press Button ---"));
  Serial.println(F("0:Standby | 1:Calibrate | 2:Debug | 3:Straight | 4:Left | 5:Right"));
}

// =========================
// Main Loop
// =========================
void loop() {
  if (!isRunning) {
    readEncoderRotation();
  }

  if (isEncoderButtonPressed()) {
    handleButtonPress();
  }

  if (!isRunning) {
    return;
  }

  switch (counter) {
    case 0:
      stopMotors();
      isRunning = false;
      break;

    case 1:
      calibrateIR();
      break;

    case 2:
      readAndNormalizeAllIR();
      printIRAsDigital();
      delay(200);
      break;

    case 3:
      runLineFollower(PRIO_STRAIGHT);
      break;

    case 4:
      runLineFollower(PRIO_LEFT);
      break;

    case 5:
      runLineFollower(PRIO_RIGHT);
      break;

    default:
      stopMotors();
      isRunning = false;
      break;
  }
}

// =========================
// Button Start/Stop Handler
// =========================
void handleButtonPress() {
  if (isRunning) {
    stopMotors();
    isRunning = false;

    if (counter == 1) {
      finalizeCalibration();
      printCalibrationData();
    } else {
      Serial.print(F("Stopped Mode "));
      Serial.println(counter);
    }
    return;
  }

  switch (counter) {
    case 0:
      stopMotors();
      Serial.println(F("Mode 0: Standby"));
      break;

    case 1:
      for (int i = 0; i < 32; i++) {
        irMin[i] = 1023;
        irMax[i] = 0;
      }
      isRunning = true;
      Serial.println(F("Mode 1: Calibrating... Sweep over Black & White, press button to finish."));
      break;

    case 2:
      isRunning = true;
      Serial.println(F("Mode 2: Live Digital IR Printout..."));
      break;

    case 3:
    case 4:
    case 5:
      resetLFRState();
      Serial.print(F("Starting LFR Mode "));
      Serial.println(counter);
      delay(300);
      isRunning = true;
      break;

    default:
      stopMotors();
      break;
  }
}

void resetLFRState() {
  state             = STATE_FOLLOW;
  lastBranchDir     = DIR_NONE;
  lastBranchIsAcute = false;
  pivotDir          = DIR_NONE;
  pivotPhase        = 0;
  endpointPhase     = 0;
  lastBranchTime    = 0;
  stateTimer        = millis();
  subTimer          = 0;
  allBlankStart     = 0;
  lastFrontError    = 0.0;
  filteredDeriv     = 0.0;
  lastCleanError    = 0.0;
  frontInverted     = false;
  rearInverted      = false;
  frontInvDebounce  = 0;
  rearInvDebounce   = 0;
}

// =========================
// Rotary Encoder Functions
// =========================
void readEncoderRotation() {
  int currentCLK = digitalRead(ENC_CLK);
  int currentDT  = digitalRead(ENC_DT);

  if (currentCLK != lastCLK && currentCLK == 1) {
    if (currentDT != currentCLK) {
      counter--;
      if (counter < 0) counter = 15;
    } else {
      counter++;
      if (counter > 15) counter = 0;
    }
    updateOutputs();
  }
  lastCLK = currentCLK;
}

bool isEncoderButtonPressed() {
  if (digitalRead(ENC_SW) == LOW) {
    if (isRunning) stopMotors();

    delay(40);
    if (digitalRead(ENC_SW) == LOW) {
      while (digitalRead(ENC_SW) == LOW);
      delay(40);
      return true;
    }
  }
  return false;
}

// =========================
// Shift Register & Motor Control
// =========================
void updateOutputs() {
  byte outData = motorState | (counter & 0x0F);

  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, LSBFIRST, outData);
  digitalWrite(LATCH_PIN, HIGH);
}

void stopMotors() {
  motorState = 0;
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
// Hybrid IR Reader (QTR-8RC + QRE1113)
// =========================
inline bool isQTRChannel(int ch) {
  return (ch <= 7 || ch >= 24);
}

int readIR(int channel) {
  PORTD = (PORTD & 0x1F) | ((channel & 0x07) << 5);
  PORTB = (PORTB & 0xFC) | ((channel >> 3) & 0x03);
  delayMicroseconds(3);

  if (isQTRChannel(channel)) {
    DDRC  |=  (1 << PC1);
    PORTC |=  (1 << PC1);
    delayMicroseconds(15);

    DDRC  &= ~(1 << PC1);
    PORTC &= ~(1 << PC1);

    delayMicroseconds(QTR_DISCHARGE_US);
    return analogRead(MUX_SIG);
  } else {
    delayMicroseconds(5);
    return analogRead(MUX_SIG);
  }
}

void readAndNormalizeAllIR() {
  uint8_t darkFrontQRE = 0;
  uint8_t darkRearQRE  = 0;

  for (int i = 0; i < 32; i++) {
    int val = readIR(i);
    uint8_t isDark = LINE_HIGH_IS_DARK ? (val > irThresh[i]) : (val < irThresh[i]);
    rawDark[i] = sensorValid[i] ? isDark : 0;

    if (i >= 16 && i <= 23) darkFrontQRE += rawDark[i];
    if (i >= 8  && i <= 15) darkRearQRE  += rawDark[i];
  }

  // Front Half Polarity (QRE1113s 16..23)
  if (!frontInverted) {
    if (darkFrontQRE >= 6 && darkFrontQRE <= 7) {
      if (++frontInvDebounce >= INV_DEBOUNCE_FRAMES) { frontInverted = true; frontInvDebounce = 0; }
    } else frontInvDebounce = 0;
  } else {
    if (darkFrontQRE <= 2) {
      if (++frontInvDebounce >= INV_DEBOUNCE_FRAMES) { frontInverted = false; frontInvDebounce = 0; }
    } else frontInvDebounce = 0;
  }

  // Rear Half Polarity (QRE1113s 8..15)
  if (!rearInverted) {
    if (darkRearQRE >= 6 && darkRearQRE <= 7) {
      if (++rearInvDebounce >= INV_DEBOUNCE_FRAMES) { rearInverted = true; rearInvDebounce = 0; }
    } else rearInvDebounce = 0;
  } else {
    if (darkRearQRE <= 2) {
      if (++rearInvDebounce >= INV_DEBOUNCE_FRAMES) { rearInverted = false; rearInvDebounce = 0; }
    } else rearInvDebounce = 0;
  }

  for (int i = 0; i < 16; i++)  s[i] = sensorValid[i] ? (rearInverted  ? (1 - rawDark[i]) : rawDark[i]) : 0;
  for (int i = 16; i < 32; i++) s[i] = sensorValid[i] ? (frontInverted ? (1 - rawDark[i]) : rawDark[i]) : 0;
}

// =========================
// Bar Error & State Transition Helpers
// =========================
bool computeFrontBarError(float &errOut, uint8_t &activeCount) {
  int32_t weightedSum = 0;
  activeCount = 0;

  for (int i = 0; i < 8; i++) {
    if (s[31 - i]) {
      weightedSum += barWeights[i];
      activeCount++;
    }
  }
  if (activeCount == 0) return false;

  errOut = (float)weightedSum / activeCount;
  return true;
}

bool computeRearError(float &errOut, uint8_t &activeCount) {
  int32_t weightedSum = 0;
  activeCount = 0;

  for (int i = 0; i < 8; i++) {
    if (s[7 - i]) {
      weightedSum += barWeights[i];
      activeCount++;
    }
  }
  if (activeCount == 0) return false;

  errOut = (float)weightedSum / activeCount;
  return true;
}

bool isCenterFrontLocked() {
  if (sensorValid[28] || sensorValid[27]) {
    return (s[28] || s[27]);
  }
  return (s[29] || s[26] || s[20] || s[19]);
}

void enterPivot(int8_t dir, unsigned long now) {
  pivotDir          = dir;
  pivotPhase        = 0;
  lastBranchIsAcute = false;
  state             = STATE_PIVOT;
  stateTimer        = now;
  subTimer          = now;
  filteredDeriv     = 0.0;
  lastFrontError    = 0.0;
}

void enterAlignAndPivot(int8_t dir, bool isAcute, unsigned long now) {
  // For 135° acute turns, the diagonal leg is already back near the axle -> pivot immediately
  if (isAcute) {
    enterPivot(dir, now);
    return;
  }
  pivotDir       = dir;
  pivotPhase     = 0;
  state          = STATE_ALIGN_AXLE;
  stateTimer     = now;
  filteredDeriv  = 0.0;
  lastFrontError = 0.0;
}

void enterEndpointBackup(unsigned long now) {
  state         = STATE_ENDPOINT_BACKUP;
  endpointPhase = 0;
  stateTimer    = now;
  subTimer      = now;
  lastBranchDir = DIR_NONE;
}

// =========================
// Core Line Follower (Anti-Overshoot PD + Acute/Endpoint FSM)
// =========================
void runLineFollower(uint8_t prio) {
  readAndNormalizeAllIR();

  float   frontErr = 0.0, rearErr = 0.0;
  uint8_t frontCount = 0, rearCount = 0;
  bool    frontBarHasLine = computeFrontBarError(frontErr, frontCount);
  bool    rearHasLine     = computeRearError(rearErr, rearCount);

  // QRE1113 X-Matrix Wing & Spine Flags
  bool upperLeft  = s[23] || s[22] || s[21];
  bool upperRight = s[16] || s[17] || s[18];
  bool lowerLeft  = s[15] || s[14] || s[13];
  bool lowerRight = s[8]  || s[9]  || s[10];

  bool leftWing    = upperLeft  || lowerLeft;
  bool rightWing   = upperRight || lowerRight;
  bool centerSpine = s[20] || s[19] || s[12] || s[11];

  // Front-bar-only flags
  bool frontBarCenter = s[29] || s[28] || s[27] || s[26];
  bool frontBarOuter  = s[31] || s[30] || s[25] || s[24];
  bool frontBarAny    = frontBarCenter || frontBarOuter;

  unsigned long now = millis();

  // Continuous side-branch & 135° acute-angle pre-latching
  if (state == STATE_FOLLOW) {
    if (leftWing && !rightWing) {
      if (lastBranchDir != DIR_LEFT) lastBranchIsAcute = false;
      lastBranchDir  = DIR_LEFT;
      lastBranchTime = now;
      if (lowerLeft) lastBranchIsAcute = true; // Backward-angled 135° leg hit lower-left
    } else if (rightWing && !leftWing) {
      if (lastBranchDir != DIR_RIGHT) lastBranchIsAcute = false;
      lastBranchDir  = DIR_RIGHT;
      lastBranchTime = now;
      if (lowerRight) lastBranchIsAcute = true; // Backward-angled 135° leg hit lower-right
    }
  }

  switch (state) {
    // -----------------------------------------
    // 1. CONTINUOUS TRACKING (Straight & S-Curves)
    // -----------------------------------------
    case STATE_FOLLOW: {
      // ONLY trigger T/+ verification when BOTH sides are present (never on a 1-sided 135° turn!)
      bool bothSides    = (upperLeft && upperRight) || (leftWing && rightWing);
      bool symmetricBar = (frontCount >= 6 && s[31] && s[24] && !(leftWing ^ rightWing));

      if (bothSides || symmetricBar) {
        state = STATE_CHECK_T_PLUS;
        stateTimer = now;
        setMotors(checkSpeed, checkSpeed);
        return;
      }

      if (frontBarHasLine) {
        float headingErr = (rearHasLine && rearCount <= 3) ? (frontErr - rearErr) : 0.0;

        float rawDeriv = frontErr - lastFrontError;
        filteredDeriv  = (0.55 * filteredDeriv) + (0.45 * rawDeriv);

        float gainScale  = (fabs(frontErr) <= 6.0) ? 0.55 : 1.0;
        float correction = gainScale * ((Kp * frontErr) + (Kd * filteredDeriv)) + (Ktheta * headingErr);

        int curSpeed = baseSpeed - (int)(Kv * fabs(frontErr));
        curSpeed = constrain(curSpeed, minSpeed, baseSpeed);

        setMotors(curSpeed + (int)correction, curSpeed - (int)correction);

        lastFrontError = frontErr;
        lastCleanError = frontErr;
      } else {
        // Front bar (31..24) is EMPTY -> Pivot for L/135° Acute, or check Dash vs. End-Point
        bool recentBranch = (lastBranchDir != DIR_NONE && (now - lastBranchTime) <= BRANCH_MEMORY_MS);

        if (leftWing && !rightWing) {
          enterAlignAndPivot(DIR_LEFT, lowerLeft || lastBranchIsAcute, now);
        } else if (rightWing && !leftWing) {
          enterAlignAndPivot(DIR_RIGHT, lowerRight || lastBranchIsAcute, now);
        } else if (recentBranch) {
          enterAlignAndPivot(lastBranchDir, lastBranchIsAcute, now);
        } else {
          // No side branch -> Enter Dash / Dead-End evaluator
          state         = STATE_DASH_BRIDGE;
          stateTimer    = now;
          allBlankStart = 0;
        }
      }
      break;
    }

    // -----------------------------------------
    // 2. VERIFY T vs + INTERSECTION
    // -----------------------------------------
    case STATE_CHECK_T_PLUS: {
      int rearCorr = (rearHasLine && rearCount <= 3) ? (int)(rearErr * 0.5) : 0;
      setMotors(checkSpeed + rearCorr, checkSpeed - rearCorr);

      unsigned long elapsed = now - stateTimer;
      bool clearedCrossbar = (elapsed >= T_PLUS_MIN_MS && !frontBarOuter);

      if (clearedCrossbar || elapsed >= T_PLUS_MAX_MS) {
        if (frontBarCenter) {
          // Confirmed '+' Intersection
          if (prio == PRIO_STRAIGHT) {
            state = STATE_IGNORE_CROSS;
            stateTimer = now;
          } else {
            enterAlignAndPivot((prio == PRIO_LEFT) ? DIR_LEFT : DIR_RIGHT, false, now);
          }
        } else {
          // Confirmed 'T' Intersection
          enterAlignAndPivot((prio == PRIO_RIGHT) ? DIR_RIGHT : DIR_LEFT, false, now);
        }
      }
      break;
    }

    // -----------------------------------------
    // 3. CROSSING '+' STRAIGHT (Briefly ignore wings)
    // -----------------------------------------
    case STATE_IGNORE_CROSS: {
      if (!frontBarAny) {
        enterAlignAndPivot((prio == PRIO_RIGHT) ? DIR_RIGHT : DIR_LEFT, false, now);
        return;
      }

      if (frontBarHasLine) {
        float corr = (Kp * 0.7) * frontErr + (Kd * 0.5) * (frontErr - lastFrontError);
        setMotors(baseSpeed + (int)corr, baseSpeed - (int)corr);
        lastFrontError = frontErr;
      }

      if ((now - stateTimer) >= IGNORE_CROSS_MS) {
        lastBranchDir     = DIR_NONE;
        lastBranchIsAcute = false;
        state = STATE_FOLLOW;
      }
      break;
    }

    // -----------------------------------------
    // 4. DASHED LINE BRIDGE vs. DEAD-END DETECTOR
    // -----------------------------------------
    case STATE_DASH_BRIDGE: {
      if (frontBarHasLine) {
        lastFrontError = frontErr;
        filteredDeriv  = 0.0;
        state = STATE_FOLLOW;
        return;
      }

      // If a QRE wing catches a side branch, pivot immediately
      if (leftWing && !rightWing) {
        enterAlignAndPivot(DIR_LEFT, lowerLeft, now);
        return;
      } else if (rightWing && !leftWing) {
        enterAlignAndPivot(DIR_RIGHT, lowerRight, now);
        return;
      }

      if (centerSpine) {
        // Still riding tail of previous line/dash
        allBlankStart = 0;
        int spineErr = (s[19] + s[11]) - (s[20] + s[12]);
        setMotors(dashSpeed + spineErr * 12, dashSpeed - spineErr * 12);
      } else if (rearHasLine && rearCount <= 3) {
        // Rear bar still on previous line/dash
        allBlankStart = 0;
        int corr = (int)(rearErr * 0.7);
        setMotors(dashSpeed + corr, dashSpeed - corr);
      } else {
        // ALL 32 SENSORS BLANK -> Time how long gap lasts to distinguish Dash vs. End-Point
        if (allBlankStart == 0) allBlankStart = now;
        setMotors(dashSpeed, dashSpeed);

        if ((now - allBlankStart) >= DASH_GAP_CONFIRM_MS) {
          // Gap exceeded dash length -> Confirmed Dead-End (End-Point)!
          enterEndpointBackup(now);
          return;
        }
      }

      // Overall failsafe
      if ((now - stateTimer) >= MAX_DASH_MS) {
        enterEndpointBackup(now);
      }
      break;
    }

    // -----------------------------------------
    // 5. DEAD-END (END-POINT) BACKUP & 180° U-TURN PREP
    // -----------------------------------------
    case STATE_ENDPOINT_BACKUP: {
      if (endpointPhase == 0) {
        // Reverse straight back until rear half touches the dead-end line
        setMotors(-backupSpeed, -backupSpeed);

        bool rearTouchedLine = rearHasLine || centerSpine || lowerLeft || lowerRight;
        if (rearTouchedLine) {
          endpointPhase = 1;
          subTimer = now;
        } else if ((now - stateTimer) >= BACKUP_MAX_MS) {
          // Failsafe: pivot anyway if reverse timed out
          enterPivot((prio == PRIO_LEFT) ? DIR_LEFT : DIR_RIGHT, now);
        }
      } else {
        // Reverse slightly further so rear axle sits squarely on the line tip
        setMotors(-backupSpeed, -backupSpeed);
        if ((now - subTimer) >= ENDPOINT_SETTLE_MS) {
          enterPivot((prio == PRIO_LEFT) ? DIR_LEFT : DIR_RIGHT, now);
        }
      }
      break;
    }

    // -----------------------------------------
    // 6. ALIGN REAR AXLE ONTO 90° CROSSBAR BEFORE PIVOTING
    // -----------------------------------------
    case STATE_ALIGN_AXLE: {
      setMotors(alignSpeed, alignSpeed);

      bool axleReached = (pivotDir == DIR_LEFT) ? s[15] : s[8];
      if (axleReached || (now - stateTimer) >= ALIGN_AXLE_MAX_MS) {
        enterPivot(pivotDir, now);
      }
      break;
    }

    // -----------------------------------------
    // 7. 4-PHASE EDGE-GUIDED PIVOT + ACTIVE COUNTER-BRAKE
    //    (Auto-handles 90°, 135° Acute, and 180° U-Turns without overshoot)
    // -----------------------------------------
    case STATE_PIVOT: {
      unsigned long elapsed = now - stateTimer;

      // Brief neutral settle before starting spin
      if (elapsed < SETTLE_STOP_MS) {
        setMotors(0, 0);
        return;
      }

      // Leading edge of front bar in the direction of rotation
      bool leadingEdgeHit = (pivotDir == DIR_LEFT)
                              ? (s[31] || s[30] || s[29])
                              : (s[24] || s[25] || s[26]);

      if (pivotPhase == 0) {
        // PHASE 0: Spin clear of old line/crossbar
        if (pivotDir == DIR_LEFT) setMotors(-turnSpeed, turnSpeed);
        else                      setMotors(turnSpeed, -turnSpeed);

        if (elapsed >= (SETTLE_STOP_MS + PIVOT_CLEAR_MS) && !frontBarCenter) {
          pivotPhase = 1;
        }
      } else if (pivotPhase == 1) {
        // PHASE 1: Fast seek until leading edge spots the outgoing line
        if (isCenterFrontLocked()) {
          pivotPhase = 3;
          subTimer = now;
        } else if (leadingEdgeHit) {
          pivotPhase = 2;
        } else {
          if (pivotDir == DIR_LEFT) setMotors(-turnSpeed, turnSpeed);
          else                      setMotors(turnSpeed, -turnSpeed);
        }
      } else if (pivotPhase == 2) {
        // PHASE 2: Slow creep from leading edge to center (28/27)
        if (isCenterFrontLocked()) {
          pivotPhase = 3;
          subTimer = now;
        } else {
          if (pivotDir == DIR_LEFT) setMotors(-slowTurnSpeed, slowTurnSpeed);
          else                      setMotors(slowTurnSpeed, -slowTurnSpeed);
        }
      } else {
        // PHASE 3: Active counter-spin brake pulse to dead-stop rotational inertia
        if (pivotDir == DIR_LEFT) setMotors(brakeTorque, -brakeTorque);
        else                      setMotors(-brakeTorque, brakeTorque);

        if ((now - subTimer) >= PIVOT_BRAKE_MS) {
          lastBranchDir     = DIR_NONE;
          lastBranchIsAcute = false;
          lastFrontError    = 0.0;
          filteredDeriv     = 0.0;
          state = STATE_FOLLOW;
          return;
        }
      }

      // Failsafe timeout
      if (elapsed >= MAX_PIVOT_MS) {
        lastBranchDir     = DIR_NONE;
        lastBranchIsAcute = false;
        state = STATE_FOLLOW;
      }
      break;
    }
  }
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

void finalizeCalibration() {
  for (int i = 0; i < 32; i++) {
    int span = irMax[i] - irMin[i];
    if (span >= MIN_VALID_SPAN) {
      irThresh[i]    = irMin[i] + (span / 2);
      sensorValid[i] = true;
    } else {
      irThresh[i]    = 512;
      sensorValid[i] = false;
      Serial.print(F("WARN Weak CH"));
      Serial.print(i);
      Serial.print(F(" span="));
      Serial.println(span);
    }
  }
}

void printCalibrationData() {
  Serial.println(F("--- CALIBRATION RESULTS ---"));
  for (int i = 0; i < 32; i++) {
    Serial.print(F("CH"));    Serial.print(i);
    Serial.print(F(": Min="));  Serial.print(irMin[i]);
    Serial.print(F(" Max="));   Serial.print(irMax[i]);
    Serial.print(F(" Span="));  Serial.print(irMax[i] - irMin[i]);
    Serial.print(F(" Thr="));   Serial.print(irThresh[i]);
    Serial.println(sensorValid[i] ? F(" [OK]") : F(" [MASKED]"));
  }
  Serial.println(F("---------------------------"));
}

void printIRAsDigital() {
  Serial.print(F("FrontInv=")); Serial.print(frontInverted);
  Serial.print(F(" | RearInv=")); Serial.println(rearInverted);

  for (int i = 31; i >= 0; i--) {
    Serial.print(s[i]);
    if (i == 24 || i == 16 || i == 8 || i == 0) {
      Serial.print(F("  [")); Serial.print(i + 7); Serial.print(F("..")); Serial.print(i); Serial.println(F("]"));
    } else {
      Serial.print(' ');
    }
  }
  Serial.println(F("---------------------------"));
}