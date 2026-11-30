// =========================
// KY-040 (Rotary Encoder)
// =========================
#define ENC_CLK 2
#define ENC_DT  3
#define ENC_SW  4

// =========================
// 74HC595 (Shift Register)
// =========================
#define DATA_PIN  12
#define CLOCK_PIN 13
#define LATCH_PIN A0

int counter = 0;
int lastCLK;

// =========================
// IR Array (32 IRs via MUX)
// =========================
#define MUX_S0  5
#define MUX_S1  6
#define MUX_S2  7
#define MUX_S3  8
#define MUX_S4  9
#define MUX_SIG A1

// Arrays to hold calibration data for 32 sensors
int irMin[32];
int irMax[32];

void setup() {
  Serial.begin(9600);

  // Encoder setup
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  // Shift register setup
  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  // Read initial state of the clock pin
  lastCLK = digitalRead(ENC_CLK);

  // Initialize LEDs to 0
  setLEDs(counter);

  // IR MUX setup
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_S4, OUTPUT);
  pinMode(MUX_SIG, INPUT);

  // Initialize calibration arrays (Min to max possible, Max to min possible)
  for (int i = 0; i < 32; i++) {
    irMin[i] = 1023; // Max 10-bit analog value
    irMax[i] = 0;    // Min analog value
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
      if (counter < 0) counter = 15; // Wrap around to 15
    } else {
      counter++;
      if (counter > 15) counter = 0; // Wrap around to 0
    }
    
    // Update LEDs immediately when menu changes
    setLEDs(counter);
  }
  lastCLK = currentCLK;

  // =========================
  // 2. ENCODER BUTTON ACTION
  // =========================
  if (digitalRead(ENC_SW) == LOW) {
    delay(50); // Debounce
    if (digitalRead(ENC_SW) == LOW) {
      
      // If we press the button while in calibration mode, print the results.
      // Otherwise, reset the counter to 0.
      if (counter == 1) {
        printCalibrationData();
      } else {
        counter = 0;
        setLEDs(counter);
      }
      
      while(digitalRead(ENC_SW) == LOW); // Wait for button release
      delay(50);
    }
  }
  Serial.println(counter);
  // =========================
  // 3. MENU / MODE SELECTOR
  // =========================
  switch (counter) {
    case 0:
      // Mode 0: Standby / Idle
      // Robot does nothing here
      //printCalibrationData();
      break;

    case 1:
      // Mode 1: Manual Calibration
      // Continuously updates min/max values. Sweep the sensor array 
      // back and forth across the line while in this mode.
      //delay(1000);
      calibrateIR();
      printCalibrationData();
      //printIRAsDigital();
      break;

    case 2:
      // Mode 2: standby
      printIRAsDigital();
      break;

    // Cases 3 through 15 can be added as needed
    default:
      break;
  }
  //delay(2000);
}


// =========================
// Display 0-15 on LEDs
// =========================
void setLEDs(byte value) {
  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, LSBFIRST, value);
  digitalWrite(LATCH_PIN, HIGH);
}


// =========================
// Read specific MUX channel (0-31)
// =========================
int readIR(int channel) {
  // Write the channel number in binary to the selection pins
  digitalWrite(MUX_S0, (channel>>0)&1);
  digitalWrite(MUX_S1, (channel>>1)&1);
  digitalWrite(MUX_S2, (channel>>2)&1);
  digitalWrite(MUX_S3, (channel>>3)&1);
  digitalWrite(MUX_S4, (channel>>4)&1);

  // Small delay to allow multiplexer switching and ADC to settle
  delayMicroseconds(10);
  
  return analogRead(MUX_SIG);
}


// =========================
// Manual Calibration
// =========================
void calibrateIR() {
  for (int i = 0; i < 32; i++) {
    int val = readIR(i);
    
    // Find the lowest reflection (e.g., black line)
    if (val < irMin[i]) {
      irMin[i] = val;
    }
    
    // Find the highest reflection (e.g., white surface)
    if (val > irMax[i]) {
      irMax[i] = val;
    }
  }

}


// =========================
// Debug: Print Calibration
// =========================
void printCalibrationData() {
  Serial.println("--- CALIBRATION RESULTS ---");
  for (int i = 0; i < 32; i++) {
    Serial.print("CH");
    Serial.print(i);
    Serial.print(": Min=");
    Serial.print(irMin[i]);
    Serial.print("  Max=");
    Serial.println(irMax[i]);
  }
  Serial.println("---------------------------");
}

void printIRAsDigital(){
  Serial.println("--- CALIBRATION RESULTS DIGITAL ---");
  for (int i = 0; i < 32; i++) {
    int temp;
    if(readIR(i)>(irMin[i]+((irMax[i]-irMin[i])/2)))temp = 1;
    else temp = 0;
    //temp = readIR(i);
    if(i<8){
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    else if (i==8) {
      Serial.println();
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    else if(i<16){
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    else if (i==16) {
      Serial.println();
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    else if(i<24){
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    else if (i==24) {
      Serial.println();
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    else{
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" : ");
      Serial.print(temp);
      Serial.print(" ; ");
    }
    
  }
  Serial.println();
  Serial.println("---------------------------");
}