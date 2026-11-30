// =========================
// KY-040
// =========================
#define ENC_CLK 2
#define ENC_DT  3
#define ENC_SW  4

// =========================
// 74HC595
// =========================
#define DATA_PIN  12
#define CLOCK_PIN 13
#define LATCH_PIN A0

int counter = 0;
int lastCLK;

void setup() {
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  lastCLK = digitalRead(ENC_CLK);

  setLEDs(counter);
}

void loop() {

  int currentCLK = digitalRead(ENC_CLK);

  // Detect encoder rotation
  if (currentCLK != lastCLK) {

    if (digitalRead(ENC_DT) != currentCLK) {
      // Clockwise
      counter++;

      if (counter > 15)
        counter = 0;

    } else {
      // Counter-clockwise
      counter--;

      if (counter < 0)
        counter = 15;
    }

    setLEDs(counter);
  }

  lastCLK = currentCLK;
}


// =========================
// Display 0-15 on LEDs
// Q4 = MSB
// Q7 = LSB
// =========================
void setLEDs(byte value) {

  /*
      Value bits:

      Bit 3 = MSB → Q4 → LED1
      Bit 2        → Q5 → LED2
      Bit 1        → Q6 → LED3
      Bit 0 = LSB → Q7 → LED4
  */

  byte output = 0;

  output |= ((value >> 3) & 0x01) << 4;  // Q4 = bit 3
  output |= ((value >> 2) & 0x01) << 5;  // Q5 = bit 2
  output |= ((value >> 1) & 0x01) << 6;  // Q6 = bit 1
  output |= ((value >> 0) & 0x01) << 7;  // Q7 = bit 0

  digitalWrite(LATCH_PIN, LOW);

  shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, output);

  digitalWrite(LATCH_PIN, HIGH);
}