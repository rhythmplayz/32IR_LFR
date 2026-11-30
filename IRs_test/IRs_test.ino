// =========================
// 32-Channel IR MUX
// =========================

#define MUX_S0  5
#define MUX_S1  6
#define MUX_S2  7
#define MUX_S3  8
#define MUX_S4  9

#define MUX_SIG A1


void setup() {

  Serial.begin(115200);

  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_S4, OUTPUT);

  pinMode(MUX_SIG, INPUT);

  Serial.println("32-Channel IR Sensor Test");
}


void loop() {

  // Print 32 sensors as 4 rows × 8 columns

  for (byte row = 0; row < 4; row++) {

    for (byte col = 0; col < 8; col++) {

      byte channel = row * 8 + col;

      int value = readIR(channel);

      Serial.print(value);

      if (col < 7)
        Serial.print("\t");
    }

    Serial.println();
  }

  Serial.println("-------------------------------");

  delay(3000);
}


// =========================
// Select 1 of 32 channels
// =========================

void selectMuxChannel(byte channel) {

  // S0-S3 select channel on 4067

  digitalWrite(MUX_S0, channel & 0x01);
  digitalWrite(MUX_S1, (channel >> 1) & 0x01);
  digitalWrite(MUX_S2, (channel >> 2) & 0x01);
  digitalWrite(MUX_S3, (channel >> 3) & 0x01);

  // S4 selects which 4067

  digitalWrite(MUX_S4, (channel >> 4) & 0x01);

  delayMicroseconds(10);
}


// =========================
// Read IR sensor
// =========================

int readIR(byte channel) {

  selectMuxChannel(channel);

  return analogRead(MUX_SIG);
}