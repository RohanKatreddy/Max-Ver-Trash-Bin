// ====== Simple Encoder Rotation Counter (UNO) ======
// HOW TO USE:
// 1) Upload. Open Serial Monitor @ 115200.
// 2) Press 'z' to zero counts.
// 3) Slowly turn one wheel EXACTLY one full output-shaft revolution.
// 4) Read counts for that wheel. That's your measured CPR_OUT.
//    (Factory guess is ~16 * 46 = 736; adjust CPR_GUESS below if needed.)

// --- Encoder pins (same as your main sketch) ---
const uint8_t ENC1_A = 2;   // interrupt-capable
const uint8_t ENC1_B = 4;
const uint8_t ENC2_A = 3;   // interrupt-capable
const uint8_t ENC2_B = 5;

// --- Direction switches (so forward turn reads positive) ---
int ENCODER1_DIR = +1;   // flip to -1 if your "forward" sign is backward
int ENCODER2_DIR = +1;

// --- CPR guess (used only to show revs/deg live) ---
const long CPR_GUESS = 16L * 46L;   // 16 ticks/motor-rev * 46:1 ≈ 736 counts per OUTPUT rev

// --- State ---
volatile long count1 = 0;
volatile long count2 = 0;

void isr1() {
  int a = digitalRead(ENC1_A);
  int b = digitalRead(ENC1_B);
  count1 += ((a == b) ? +1 : -1) * ENCODER1_DIR;   // CHANGE on A, XOR dir
}
void isr2() {
  int a = digitalRead(ENC2_A);
  int b = digitalRead(ENC2_B);
  count2 += ((a == b) ? +1 : -1) * ENCODER2_DIR;
}

void setup() {
  Serial.begin(115200);

  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC1_A), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isr2, CHANGE);

  Serial.println(F("Encoder Rotation Counter"));
  Serial.println(F("Press 'z' to zero counts. Turn a wheel by hand; watch counts/revs/deg."));
  Serial.print(F("CPR_GUESS = ")); Serial.println(CPR_GUESS);
}

void loop() {
  // handle 'z' to zero
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') {
      noInterrupts();
      count1 = 0; count2 = 0;
      interrupts();
      Serial.println(F("Zeroed counts."));
    }
  }

  // snapshot counts
  noInterrupts();
  long c1 = count1;
  long c2 = count2;
  interrupts();

  // compute live revs/deg from guess (for convenience)
  float rev1 = (float)c1 / (float)CPR_GUESS;
  float rev2 = (float)c2 / (float)CPR_GUESS;
  float deg1 = rev1 * 360.0f;
  float deg2 = rev2 * 360.0f;

  // print every ~200 ms
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last >= 200) {
    last = now;
    Serial.print(F("M1: counts=")); Serial.print(c1);
    Serial.print(F("  rev~="));     Serial.print(rev1, 3);
    Serial.print(F("  deg~="));     Serial.print(deg1, 1);

    Serial.print(F("   ||   M2: counts=")); Serial.print(c2);
    Serial.print(F("  rev~="));             Serial.print(rev2, 3);
    Serial.print(F("  deg~="));             Serial.println(deg2, 1);
  }
}
