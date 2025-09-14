// =================== MOTOR + ENCODER (yours) ===================
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENA 11
#define ENB 10

const uint8_t ENC1_A = 2;   // interrupt-capable
const uint8_t ENC1_B = 4;
const uint8_t ENC2_A = 3;   // interrupt-capable
const uint8_t ENC2_B = 5;

const float TICKS_PER_MOTOR_REV = 16.0f;         // 8 on A:RISING -> ~16 on CHANGE
const float GEAR_RATIO = 46.0f;
const float CPR_OUT = TICKS_PER_MOTOR_REV * GEAR_RATIO;

bool MOTOR1_INV = false;   // flip drive if this wheel spins the wrong way
bool MOTOR2_INV = true;
int  ENCODER1_DIR = -1;    // flip sign if forward shows negative RPM
int  ENCODER2_DIR = +1;

// === Robot geometry (SET THESE!) ===
const float WHEEL_DIAM_MM = 63.0f;   // your wheel diameter, mm
const float TRACK_MM      = 178.5f;  // center-to-center distance between wheels, mm  
const float TURN_K = 1.02f; // try 1.02 or 0.98 to calibrate


float Kp = 1.0f;
float Ki = 0.20f;
float Kd = 0.01f;

float targetRPM1 = 0.0f;
float targetRPM2 = 0.0f;

volatile long count1 = 0, count2 = 0;
long lastCount1 = 0, lastCount2 = 0;
unsigned long t_prev = 0;

// PID state
float I1 = 0.0f, I2 = 0.0f;
float e1_prev = 0.0f, e2_prev = 0.0f;

// =================== RC RECEIVER (FS-iA6B A0..A3) ===================
#include <avr/interrupt.h>

#define CH1_BIT PC0   // A0 (steer)
#define CH2_BIT PC1   // A1 (throttle manual)
#define CH6_BIT PC2   // A2 (throttle part-manual)
#define CH9_BIT PC3   // A3 (mode switch)

const uint8_t CH1_BM = _BV(CH1_BIT);
const uint8_t CH2_BM = _BV(CH2_BIT);
const uint8_t CH6_BM = _BV(CH6_BIT);
const uint8_t CH9_BM = _BV(CH9_BIT);

volatile uint32_t rise_t[4] = {0,0,0,0};
volatile uint16_t width_us[4] = {0,0,0,0};
volatile uint8_t lastPINC = 0;
enum Mode : uint8_t { MANUAL=0, PART=1, AUTO=2 };


static inline void handleEdge(uint8_t mask, uint8_t idx, uint8_t now, uint32_t t) {
  if (now & mask) {                 // rising
    rise_t[idx] = t;
  } else {                          // falling
    uint32_t dt = t - rise_t[idx];
    if (dt >= 800 && dt <= 2200) width_us[idx] = (uint16_t)dt;
  }
}
ISR(PCINT1_vect) {                  // pin-change on PORTC (A0..A5)
  uint8_t now = PINC;
  uint8_t changed = now ^ lastPINC;
  uint32_t t = micros();

  if (changed & CH1_BM) handleEdge(CH1_BM, 0, now, t); // CH1 on A0
  if (changed & CH2_BM) handleEdge(CH2_BM, 1, now, t); // CH2 on A1
  if (changed & CH6_BM) handleEdge(CH6_BM, 2, now, t); // CH6 on A2
  if (changed & CH9_BM) handleEdge(CH9_BM, 3, now, t); // CH9 on A3

  lastPINC = now;
}

// =================== ENCODER ISRs ===================
void isr1() {
  int a = digitalRead(ENC1_A);
  int b = digitalRead(ENC1_B);
  count1 += ((a == b) ? +1 : -1) * ENCODER1_DIR;
}
void isr2() {
  int a = digitalRead(ENC2_A);
  int b = digitalRead(ENC2_B);
  count2 += ((a == b) ? +1 : -1) * ENCODER2_DIR;
}

// =================== DRIVE HELPERS ===================
static inline int clamp255(int x){ if (x>255) return 255; if (x<-255) return -255; return x; }

void driveOne(int inA, int inB, int en, bool invert, int u) {
  int cmd = invert ? -u : u;   // positive u = robot-forward for this wheel
  int mag = abs(cmd); if (mag > 255) mag = 255;
  if (cmd >= 0) { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else          { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
  analogWrite(en, mag);
}
void driveBoth(int u1, int u2) {
  // keep your cross-map u2->ENA, u1->ENB
  driveOne(IN1, IN2, ENA, MOTOR1_INV, clamp255(u2));
  driveOne(IN3, IN4, ENB, MOTOR2_INV, clamp255(u1));
}
void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
}

// =================== RC → TARGET MIXING ===================

float mapPulseToNorm(uint16_t us, uint16_t minUs=1000, uint16_t midUs=1500, uint16_t maxUs=2000, uint16_t dead=20) {
  if (us == 0) return 0.0f;
  if (us > midUs+dead) return (float)(us - (midUs+dead)) / (float)(maxUs-(midUs+dead));   // 0..1
  if (us < midUs-dead) return -(float)((midUs-dead) - us) / (float)((midUs-dead)-minUs);  // -1..0
  return 0.0f;
}
Mode modeFromCh9(uint16_t us) {
  if (us < 1250) return MANUAL;
  if (us > 1750) return AUTO;
  return PART;
}

const float MAX_RPM_CMD = 220.0f;  // cap for commanded speed

void computeTargetsFromRC() {
  uint16_t ch1, ch2, ch6, ch9;
  noInterrupts();
  ch1 = width_us[0]; ch2 = width_us[1]; ch6 = width_us[2]; ch9 = width_us[3];
  interrupts();

  Mode m = modeFromCh9(ch9);

  // normalized inputs
  float steer = mapPulseToNorm(ch1);    // -1..+1
  float thr_m = mapPulseToNorm(ch2);    // manual throttle
  float thr_p = mapPulseToNorm(ch6);    // part-manual throttle

  float throttle = 0.0f;

  if (m == MANUAL) {
    throttle = thr_m;
  } else if (m == PART) {
    throttle = thr_p;                  // speed only from CH6
  } else { // AUTO
    // leave throttle=0, steering ignored; autonomousUpdate() will set targets
  }

  if (m == AUTO) {
    // autonomous sets targetRPM1/2. Do nothing here.
  } else {
    // Simple differential mix: left = throttle + steer, right = throttle - steer
    float left  = throttle + steer;
    float right = throttle - steer;
    // clamp to [-1, 1]
    if (left  > 1) left  = 1; if (left  < -1) left  = -1;
    if (right > 1) right = 1; if (right < -1) right = -1;

    targetRPM1 = left  * MAX_RPM_CMD;   // robot-forward positive
    targetRPM2 = right * MAX_RPM_CMD;
  }
}

// Stub autonomous behavior (you said “does nothing”)

// Read a signed angle from Serial, terminated by newline. Returns true when a full number is received.
bool getAngleFromSerial(int &degOut) {
  static char buf[16];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      buf[idx] = 0;
      idx = 0;

      if (buf[0] == 0) return false;

      // Accept either "HDG:123" or "123"
      char *p = buf;
      if (p[0]=='H' && p[1]=='D' && p[2]=='G' && p[3]==':') p += 4;

      // optional leading spaces or '+' sign
      while (*p == ' ' || *p == '+') ++p;

      char *endp = nullptr;
      long v = strtol(p, &endp, 10);
      if (endp == p) return false;  // no digits parsed

      if (v < -180) v = -180;
      if (v >  180) v =  180;
      degOut = (int)v;
      return true;
    }

    if (idx < sizeof(buf) - 1) buf[idx++] = ch;
    else idx = 0;  // overflow guard: reset buffer
  }
  return false;
}


// Blocking turn: spins wheels opposite directions until the encoder travel matches the requested angle.
// Negative deg = LEFT (CCW), Positive deg = RIGHT (CW). Uses your existing PID + driveBoth().
void turnDegrees(int deg, float speedRPM = 120.0f, unsigned long timeout_ms = 8000) {
  if (deg == 0) return;
  if (speedRPM < 20)  speedRPM = 20;
  if (speedRPM > 170) speedRPM = 170;

  // countsNeeded = |deg| * TRACK / (360 * WHEEL_DIAM) * CPR_OUT
  const float countsNeededF = fabs((float)deg) * (TRACK_MM / (360.0f * WHEEL_DIAM_MM)) * CPR_OUT;
  const long  countsNeeded  = (long)(TURN_K * countsNeededF + 0.5f);

  // snapshot starting counts
  noInterrupts();
  long c1_0 = count1;
  long c2_0 = count2;
  interrupts();

  // reset PID memory
  I1 = I2 = 0.0f;
  e1_prev = e2_prev = 0.0f;

  // Your sign rule: negative = LEFT (CCW), positive = RIGHT (CW)
  // For our wheel commands: +sgn -> left fwd, right back (CCW). So:
  const float sgn = (deg < 0) ? +1.0f : -1.0f;

  unsigned long t0 = millis();
  unsigned long last = t0;

  // local last-counts for RPM estimate inside this routine
  long lastC1 = c1_0;
  long lastC2 = c2_0;

  while (true) {
    if (millis() - t0 > timeout_ms) break;

    unsigned long now = millis();
    float dt = (now - last) / 1000.0f;
    if (dt <= 0) dt = 0.001f;
    last = now;

    // set opposite RPM targets for in-place spin
    targetRPM1 =  sgn * speedRPM;   // left wheel forward if turning LEFT
    targetRPM2 = -sgn * speedRPM;   // right wheel backward

    // --- inline PID update (same form as your loop) ---
    noInterrupts();
    long c1 = count1, c2 = count2;
    interrupts();

    long d1 = c1 - lastC1; lastC1 = c1;
    long d2 = c2 - lastC2; lastC2 = c2;

    float rpm1 = (d1 / CPR_OUT) / dt * 60.0f;
    float rpm2 = (d2 / CPR_OUT) / dt * 60.0f;

    float e1 = targetRPM1 - rpm1;
    float e2 = targetRPM2 - rpm2;

    float de1 = (e1 - e1_prev) / dt;
    float de2 = (e2 - e2_prev) / dt;

    float u1p = Kp*e1 + Ki*I1 + Kd*de1;
    float u2p = Kp*e2 + Ki*I2 + Kd*de2;

    if (abs(u1p) < 255) I1 += e1 * dt;
    if (abs(u2p) < 255) I2 += e2 * dt;

    int u1 = clamp255((int)(Kp*e1 + Ki*I1 + Kd*de1));
    int u2 = clamp255((int)(Kp*e2 + Ki*I2 + Kd*de2));
    driveBoth(u1, u2);

    e1_prev = e1; e2_prev = e2;

    // stop condition: average absolute travel hit target
    long dl = labs(c1 - c1_0);
    long dr = labs(c2 - c2_0);
    long avgCounts = (dl + dr) / 2;
    if (avgCounts >= countsNeeded) break;
  }

  stopMotors();
  targetRPM1 = targetRPM2 = 0.0f;
}


void autonomousUpdate(float dt) {
  int angleDeg;
  if (getAngleFromSerial(angleDeg)) {
    // Negative = left, Positive = right (handled inside turnDegrees)
    Serial.println(angleDeg);
    turnDegrees(angleDeg, 120.0f);  // pick a turn speed you like (e.g., 80–140 RPM)
  }

}

// =================== SETUP/LOOP ===================
void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC1_A), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isr2, CHANGE);

  // RC pins A0..A3, no pullups
  pinMode(A0, INPUT); pinMode(A1, INPUT); pinMode(A2, INPUT); pinMode(A3, INPUT);
  lastPINC = PINC;
  PCICR  |= _BV(PCIE1);                              // enable pin-change on PORTC
  PCMSK1 |= CH1_BM | CH2_BM | CH6_BM | CH9_BM;       // watch A0..A3

  stopMotors();
  t_prev = millis();
}

void loop() {
  const unsigned long Tms = 100; // 100 ms update
  unsigned long now = millis();
  if (now - t_prev < Tms) return;

  float dt = (now - t_prev) / 1000.0f;
  t_prev = now;

  // === Read RC and set targets per mode ===
  uint16_t ch9_snapshot;
  noInterrupts(); ch9_snapshot = width_us[3]; interrupts();
  Mode m = modeFromCh9(ch9_snapshot);
  if (m == AUTO) autonomousUpdate(dt);     // stub
  computeTargetsFromRC();

  // === Encoder snapshot ===
  noInterrupts();
  long c1 = count1, c2 = count2;
  interrupts();

  long d1 = c1 - lastCount1; lastCount1 = c1;
  long d2 = c2 - lastCount2; lastCount2 = c2;

  float rpm1 = (d1 / CPR_OUT) / dt * 60.0f;
  float rpm2 = (d2 / CPR_OUT) / dt * 60.0f;

  // === PID per wheel ===
  float e1 = targetRPM1 - rpm1;
  float e2 = targetRPM2 - rpm2;

  float de1 = (e1 - e1_prev) / dt;
  float de2 = (e2 - e2_prev) / dt;

  float u1_p = Kp*e1 + Ki*I1 + Kd*de1;
  float u2_p = Kp*e2 + Ki*I2 + Kd*de2;

  if (abs(u1_p) < 255) I1 += e1 * dt;
  if (abs(u2_p) < 255) I2 += e2 * dt;

  int u1 = clamp255((int)(Kp*e1 + Ki*I1 + Kd*de1));
  int u2 = clamp255((int)(Kp*e2 + Ki*I2 + Kd*de2));

  driveBoth(u1, u2);

  e1_prev = e1; e2_prev = e2;

  // Debug
  if ((millis() / 200) % 2 == 0) { // print at ~5 Hz to keep serial light
    // Serial.print("MODE: "); Serial.print(m==MANUAL?"MANUAL":(m==PART?"PART":"AUTO"));
    // Serial.print(" | T1: "); Serial.print(targetRPM1,1);
    // Serial.print(" T2: "); Serial.print(targetRPM2,1);
    // Serial.print(" | RPM1: "); Serial.print(rpm1,1);
    // Serial.print(" RPM2: "); Serial.print(rpm2,1);
    // Serial.print(" | PWM1: "); Serial.print(u1);
    // Serial.print(" PWM2: "); Serial.println(u2);
  }
}
