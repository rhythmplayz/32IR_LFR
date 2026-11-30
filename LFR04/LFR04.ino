// =========================================================================
// 32-IR Hybrid Line Follower (Arduino Nano) — Fast & Anti-Wobble Tuned
// - Front (31..24) & Rear (7..0): QTR-8RC (fixed-window charge & sample)
// - X-Matrix (23..8):             QRE1113 (direct analog read + polarity)
// - Menu:                         KY-040 Rotary Encoder (Button Start/Stop)
// - Outputs:                      74HC595 (Q0-Q3 Motors, Q4-Q7 Menu LEDs)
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
// Tune between 80 and 350 us using Mode 1 calibration output.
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
// Speed & PID Tuning Parameters (Upgraded for Fast Tracking & Crisp Turns)
// =========================
int baseSpeed     = 135; // Straight-line cruising speed (0-255)
int maxSpeed      = 220; // Outer-wheel ceiling during sharp carving
int minSpeed      = 85;  // Minimum forward speed on tight S-curves
int checkSpeed    = 95;  // Speed while advancing to verify T vs +
int dashSpeed     = 110; // Speed while bridging a dash gap
int turnSpeed     = 180; // Stage 1 fast pivot speed
int slowTurnSpeed = 75;  // Stage 2 deceleration speed as line enters front bar
int brakeSpeed    = 90;  // Brief reverse brake pulse before pivoting

// Anti-wobble PD + gentle heading gains
float Kp     = 3.2;  // Front lateral error gain
float Kd     = 16.0; // Filtered derivative damping (kills wobble & S-curve overshoot)
float Ktheta = 0.15; // Gentle rear-bar heading term (low so QTR noise won't wobble)
float Kv     = 1.4;  // Dynamic slowdown factor on curves

// Timing thresholds (ms) — scaled for baseSpeed ~135
const unsigned long T_PLUS_MIN_MS    = 35;  // Min advance before testing T vs +
const unsigned long T_PLUS_MAX_MS    = 130; // Failsafe max advance time
const unsigned long IGNORE_CROSS_MS  = 90;  // Ignore wings after confirming '+' straight
const unsigned long BRANCH_MEMORY_MS = 260; // Memory window for L / acute pre-latch
const unsigned long BRAKE_MS         = 25;  // Reverse brake pulse before pivot (set 0 to disable)
const unsigned long PIVOT_MIN_MS     = 55;  // Blind pivot time after brake to clear old leg
const unsigned long MAX_PIVOT_MS     = 900; // Failsafe pivot timeout
const unsigned long MAX_DASH_MS      = 420; // Max gap hold before spin recovery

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

const uint8_t STATE_FOLLOW       = 0;
const uint8_t STATE_CHECK_T_PLUS = 1;
const uint8_t STATE_IGNORE_CROSS = 2;
const uint8_t STATE_DASH_BRIDGE  = 3;
const uint8_t STATE_PIVOT        = 4;

uint8_t       state          = STATE_FOLLOW;
int8_t        lastBranchDir  = DIR_NONE;
int8_t        pivotDir       = DIR_NONE;
unsigned long lastBranchTime = 0;
unsigned long stateTimer     = 0;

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
  // 1. Only scroll menu while stopped
  if (!isRunning) {
    readEncoderRotation();
  }

  // 2. Encoder Button -> Start / Stop Gate
  if (isEncoderButtonPressed()) {
    handleButtonPress();
  }

  // 3. Wait until button starts the selected mode
  if (!isRunning) {
    return;
  }

  // 4. Execute Active Mode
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

  // Start selected mode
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
      delay(300); // Pause so hand clears chassis
      isRunning = true;
      break;

    default:
      stopMotors();
      break;
  }
}

void resetLFRState() {
  state            = STATE_FOLLOW;
  lastBranchDir    = DIR_NONE;
  pivotDir         = DIR_NONE;
  lastBranchTime   = 0;
  stateTimer       = millis();
  lastFrontError   = 0.0;
  filteredDeriv    = 0.0;
  lastCleanError   = 0.0;
  frontInverted    = false;
  rearInverted     = false;
  frontInvDebounce = 0;
  rearInvDebounce  = 0;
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
    // Immediate safety stop if running
    if (isRunning) stopMotors();

    delay(40); // Debounce
    if (digitalRead(ENC_SW) == LOW) {
      while (digitalRead(ENC_SW) == LOW); // Wait until released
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
  // Fast direct port MUX select: D5-D7 (PD5-PD7) and D8-D9 (PB0-PB1)
  PORTD = (PORTD & 0x1F) | ((channel & 0x07) << 5);
  PORTB = (PORTB & 0xFC) | ((channel >> 3) & 0x03);
  delayMicroseconds(3);

  if (isQTRChannel(channel)) {
    // 1. Charge QTR-8RC capacitor through bidirectional MUX (A1 = PC1)
    DDRC  |=  (1 << PC1);       // A1 as OUTPUT
    PORTC |=  (1 << PC1);       // Drive HIGH (5V)
    delayMicroseconds(15);      // Charge cap

    // 2. Switch to High-Z (clear DDRC FIRST to avoid shorting cap to GND)
    DDRC  &= ~(1 << PC1);       // A1 as INPUT
    PORTC &= ~(1 << PC1);       // Internal pull-up OFF

    // 3. Fixed discharge window: White drains fast (Low), Black holds charge (High)
    delayMicroseconds(QTR_DISCHARGE_US);
    return analogRead(MUX_SIG);
  } else {
    // Reliable QRE1113 X-matrix (8..23): standard analog read
    delayMicroseconds(5);
    return analogRead(MUX_SIG);
  }
}

void readAndNormalizeAllIR() {
  uint8_t darkFrontQRE = 0; // Reliable QRE1113s: 16..23 (8 sensors)
  uint8_t darkRearQRE  = 0; // Reliable QRE1113s: 8..15  (8 sensors)

  for (int i = 0; i < 32; i++) {
    int val = readIR(i);
    uint8_t isDark = LINE_HIGH_IS_DARK ? (val > irThresh[i]) : (val < irThresh[i]);
    rawDark[i] = sensorValid[i] ? isDark : 0;

    if (i >= 16 && i <= 23) darkFrontQRE += rawDark[i];
    if (i >= 8  && i <= 15) darkRearQRE  += rawDark[i];
  }

  // --- Front Half Polarity (Decided strictly by QRE1113 sensors 16..23) ---
  if (!frontInverted) {
    if (darkFrontQRE >= 6 && darkFrontQRE <= 7) {
      if (++frontInvDebounce >= INV_DEBOUNCE_FRAMES) {
        frontInverted = true;
        frontInvDebounce = 0;
      }
    } else {
      frontInvDebounce = 0;
    }
  } else {
    if (darkFrontQRE <= 2) {
      if (++frontInvDebounce >= INV_DEBOUNCE_FRAMES) {
        frontInverted = false;
        frontInvDebounce = 0;
      }
    } else {
      frontInvDebounce = 0;
    }
  }

  // --- Rear Half Polarity (Decided strictly by QRE1113 sensors 8..15) ---
  if (!rearInverted) {
    if (darkRearQRE >= 6 && darkRearQRE <= 7) {
      if (++rearInvDebounce >= INV_DEBOUNCE_FRAMES) {
        rearInverted = true;
        rearInvDebounce = 0;
      }
    } else {
      rearInvDebounce = 0;
    }
  } else {
    if (darkRearQRE <= 2) {
      if (++rearInvDebounce >= INV_DEBOUNCE_FRAMES) {
        rearInverted = false;
        rearInvDebounce = 0;
      }
    } else {
      rearInvDebounce = 0;
    }
  }

  // Apply polarity (masked/invalid sensors remain 0)
  for (int i = 0; i < 16; i++)  s[i] = sensorValid[i] ? (rearInverted  ? (1 - rawDark[i]) : rawDark[i]) : 0;
  for (int i = 16; i < 32; i++) s[i] = sensorValid[i] ? (frontInverted ? (1 - rawDark[i]) : rawDark[i]) : 0;
}

// =========================
// Front Bar, Rear Bar & Lock Helpers
// =========================
bool computeFrontBarError(float &errOut, uint8_t &activeCount) {
  int32_t weightedSum = 0;
  activeCount = 0;

  // Strictly Front QTR-8RC bar (31 left -> 24 right)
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

  // Rear QTR-8RC bar (7 left -> 0 right)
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
  pivotDir       = dir;
  state          = STATE_PIVOT;
  stateTimer     = now;
  filteredDeriv  = 0.0;
  lastFrontError = 0.0;
}

// =========================
// Core Line Follower (Anti-Wobble PD + Fast 2-Stage FSM)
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

  // Front-bar-only flags (used strictly to distinguish T vs +)
  bool frontBarCenter = s[29] || s[28] || s[27] || s[26];
  bool frontBarOuter  = s[31] || s[30] || s[25] || s[24];
  bool frontBarAny    = frontBarCenter || frontBarOuter;

  unsigned long now = millis();

  // Continuous side-branch & acute-angle pre-latching
  if (state == STATE_FOLLOW) {
    if (leftWing && !rightWing) {
      lastBranchDir  = DIR_LEFT;
      lastBranchTime = now;
    } else if (rightWing && !leftWing) {
      lastBranchDir  = DIR_RIGHT;
      lastBranchTime = now;
    }
  }

  switch (state) {
    // -----------------------------------------
    // 1. CONTINUOUS TRACKING (Straight & S-Curves)
    // -----------------------------------------
    case STATE_FOLLOW: {
      // Detect T or + intersection (both upper QRE wings hit, or wide bar + wing)
      if ((upperLeft && upperRight) || (frontCount >= 6 && (leftWing || rightWing))) {
        state = STATE_CHECK_T_PLUS;
        stateTimer = now;
        setMotors(checkSpeed, checkSpeed);
        return;
      }

      if (frontBarHasLine) {
        // Only blend rear heading when rear reading is clean (1..3 sensors)
        float headingErr = (rearHasLine && rearCount <= 3) ? (frontErr - rearErr) : 0.0;

        // Low-pass filtered derivative kills single-sensor twitch/wobble
        float rawDeriv = frontErr - lastFrontError;
        filteredDeriv  = (0.55 * filteredDeriv) + (0.45 * rawDeriv);

        // Soften gain inside center dead-zone (28 & 27) for rock-steady straights
        float gainScale = (fabs(frontErr) <= 6.0) ? 0.55 : 1.0;

        float correction = gainScale * ((Kp * frontErr) + (Kd * filteredDeriv)) + (Ktheta * headingErr);

        // Dynamic speed throttling for tight S-curves
        int curSpeed = baseSpeed - (int)(Kv * fabs(frontErr));
        curSpeed = constrain(curSpeed, minSpeed, baseSpeed);

        setMotors(curSpeed + (int)correction, curSpeed - (int)correction);

        lastFrontError = frontErr;
        lastCleanError = frontErr;
      } else {
        // Front bar (31..24) is EMPTY:
        // 1) Immediate pivot if a wing is active or latched recently (L-turns, acute angles)
        bool recentBranch = (lastBranchDir != DIR_NONE && (now - lastBranchTime) <= BRANCH_MEMORY_MS);
        if (leftWing && !rightWing) {
          enterPivot(DIR_LEFT, now);
        } else if (rightWing && !leftWing) {
          enterPivot(DIR_RIGHT, now);
        } else if (recentBranch) {
          enterPivot(lastBranchDir, now);
        } else if (s[20] || s[19]) {
          // 2) QRE1113 center fallback (protects against brief QTR-8RC glare/dropout on straights)
          int spineErr = (int)s[19] - (int)s[20];
          setMotors(baseSpeed + spineErr * 18, baseSpeed - spineErr * 18);
        } else {
          // 3) No wings, no front line -> Dashed line gap
          state = STATE_DASH_BRIDGE;
          stateTimer = now;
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

      // Test only after outer front sensors clear the crossbar (or on timeout)
      bool clearedCrossbar = (elapsed >= T_PLUS_MIN_MS && !frontBarOuter);
      if (clearedCrossbar || elapsed >= T_PLUS_MAX_MS) {
        if (frontBarCenter) {
          // Confirmed '+' Intersection (straight line continues past crossbar)
          if (prio == PRIO_STRAIGHT) {
            state = STATE_IGNORE_CROSS;
            stateTimer = now;
          } else {
            enterPivot((prio == PRIO_LEFT) ? DIR_LEFT : DIR_RIGHT, now);
          }
        } else {
          // Confirmed 'T' Intersection (dead end past crossbar)
          enterPivot((prio == PRIO_RIGHT) ? DIR_RIGHT : DIR_LEFT, now);
        }
      }
      break;
    }

    // -----------------------------------------
    // 3. CROSSING '+' STRAIGHT (Briefly ignore wings)
    // -----------------------------------------
    case STATE_IGNORE_CROSS: {
      // Failsafe: if the front bar drops to all blank, it was actually a 'T'
      if (!frontBarAny) {
        enterPivot((prio == PRIO_RIGHT) ? DIR_RIGHT : DIR_LEFT, now);
        return;
      }

      if (frontBarHasLine) {
        float corr = (Kp * 0.7) * frontErr + (Kd * 0.5) * (frontErr - lastFrontError);
        setMotors(baseSpeed + (int)corr, baseSpeed - (int)corr);
        lastFrontError = frontErr;
      }

      if ((now - stateTimer) >= IGNORE_CROSS_MS) {
        lastBranchDir = DIR_NONE;
        state = STATE_FOLLOW;
      }
      break;
    }

    // -----------------------------------------
    // 4. DASHED LINE BRIDGE (Uses QRE spine 20/19, 12/11 & Rear 7..0)
    // -----------------------------------------
    case STATE_DASH_BRIDGE: {
      if (frontBarHasLine) {
        lastFrontError = frontErr;
        filteredDeriv  = 0.0;
        state = STATE_FOLLOW;
        return;
      }

      // If a QRE wing catches an upcoming turn or acute leg, pivot immediately
      if (leftWing && !rightWing) {
        enterPivot(DIR_LEFT, now);
        return;
      } else if (rightWing && !leftWing) {
        enterPivot(DIR_RIGHT, now);
        return;
      }

      if (centerSpine) {
        int spineErr = (s[19] + s[11]) - (s[20] + s[12]);
        setMotors(dashSpeed + spineErr * 15, dashSpeed - spineErr * 15);
      } else if (rearHasLine && rearCount <= 3) {
        int corr = (int)(rearErr * 0.8);
        setMotors(dashSpeed + corr, dashSpeed - corr);
      } else {
        setMotors(dashSpeed, dashSpeed);
      }

      // Failsafe: if gap lasts too long, fall back to memory spin
      if ((now - stateTimer) >= MAX_DASH_MS) {
        enterPivot((lastCleanError >= 0) ? DIR_RIGHT : DIR_LEFT, now);
      }
      break;
    }

    // -----------------------------------------
    // 5. FAST TWO-STAGE ZERO-RADIUS PIVOT (L, T, +, Acute Angles)
    // -----------------------------------------
    case STATE_PIVOT: {
      unsigned long elapsed = now - stateTimer;

      // Phase A: Brief active brake to kill forward momentum before spinning
      if (elapsed < BRAKE_MS) {
        setMotors(-brakeSpeed, -brakeSpeed);
        return;
      }

      // Phase B: Check for line acquisition after blind clearing window
      bool approachEdgeHit = (pivotDir == DIR_LEFT)
                               ? (s[31] || s[30] || s[29])
                               : (s[24] || s[25] || s[26]);

      if (elapsed >= (BRAKE_MS + PIVOT_MIN_MS)) {
        if (isCenterFrontLocked()) {
          lastBranchDir  = DIR_NONE;
          lastFrontError = 0.0;
          filteredDeriv  = 0.0;
          state = STATE_FOLLOW;
          return;
        }
      }

      // Two-stage speed: full turnSpeed until target edge spots the line, then slowTurnSpeed to lock cleanly
      int pSpeed = (elapsed >= (BRAKE_MS + PIVOT_MIN_MS) && approachEdgeHit)
                     ? slowTurnSpeed
                     : turnSpeed;

      if (pivotDir == DIR_LEFT) {
        setMotors(-pSpeed, pSpeed);
      } else {
        setMotors(pSpeed, -pSpeed);
      }

      // Failsafe timeout
      if (elapsed >= MAX_PIVOT_MS) {
        lastBranchDir = DIR_NONE;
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