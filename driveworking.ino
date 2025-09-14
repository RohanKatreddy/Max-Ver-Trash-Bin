// === L298N pins (Arduino UNO) ===
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENA 11
#define ENB 10

// === Encoder pins ===
const uint8_t ENC1_A = 2;   // interrupt-capable
const uint8_t ENC1_B = 4;
const uint8_t ENC2_A = 3;   // interrupt-capable
const uint8_t ENC2_B = 5;

// === Encoder scaling (adjust if needed) ===
const float TICKS_PER_MOTOR_REV = 16.0f;         // if A:RISING was 8, CHANGE doubles to ~16
const float GEAR_RATIO = 46.0f;                  // ~46:1
const float CPR_OUT = TICKS_PER_MOTOR_REV * GEAR_RATIO; // counts per OUTPUT shaft rev

// === Per-wheel polarity switches ===
bool MOTOR1_INV = false;   // true flips Motor 1 drive direction
bool MOTOR2_INV = true;    // true flips Motor 2 drive direction (mirrored car usually needs this)
int  ENCODER1_DIR = -1;    // +1 or -1 so forward motion reads positive RPM
int  ENCODER2_DIR = +1;

// === PID gains ===
// Start with Ki=0, Kd=0 to verify signs, then bring them up slowly.
// Rule of thumb: Ki ≈ (Kp * Ts / Ti). With Ts≈0.1 s and Ti≈2–5 s, Ki ≈ 0.06..0.15 * (Kp/3).
float Kp = 1.9f;
float Ki = 0.4f;   // try 0 first; then 0.03..0.10
float Kd = 0.03f;   // small D; set 0 if too twitchy

// === Targets: both positive = robot-forward ===
float targetRPM1 = 170.0f;
float targetRPM2 = 170.0f;

// === State ===
volatile long count1 = 0, count2 = 0;
long lastCount1 = 0, lastCount2 = 0;
unsigned long t_prev = 0;

// PID state
float I1 = 0.0f, I2 = 0.0f;
float e1_prev = 0.0f, e2_prev = 0.0f;

// === ISRs: decode on CHANGE of A, direction via XOR rule ===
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

// === Drive helpers ===
static inline int clamp255(int x){ if (x>255) return 255; if (x<-255) return -255; return x; }

void driveOne(int inA, int inB, int en, bool invert, int u) {
  int cmd = invert ? -u : u;     // positive u = robot-forward for this wheel
  int mag = abs(cmd); if (mag > 255) mag = 255;

  if (cmd >= 0) { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else          { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }

  analogWrite(en, mag);
}

void driveBoth(int u1, int u2) {
  // NOTE: kept your cross-mapping (u2->ENA, u1->ENB) exactly as provided
  driveOne(IN1, IN2, ENA, MOTOR1_INV, clamp255(u2));
  driveOne(IN3, IN4, ENB, MOTOR2_INV, clamp255(u1));
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
}

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC1_A), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isr2, CHANGE);

  stopMotors();
  t_prev = millis();

  Serial.println("Tip: verify signs with Ki=Kd=0 first. Positive target should spin robot-forward and print positive RPM.");
}

void loop() {
  const unsigned long Tms = 100; // 100 ms update
  unsigned long now = millis();
  if (now - t_prev < Tms) return;

  float dt = (now - t_prev) / 1000.0f;
  t_prev = now;

  noInterrupts();
  long c1 = count1, c2 = count2;
  interrupts();

  long d1 = c1 - lastCount1; lastCount1 = c1;
  long d2 = c2 - lastCount2; lastCount2 = c2;

  // counts -> RPM (signed)
  float rpm1 = (d1 / CPR_OUT) / dt * 60.0f;
  float rpm2 = (d2 / CPR_OUT) / dt * 60.0f;

  // --- PID per motor ---
  // Errors
  float e1 = targetRPM1 - rpm1;
  float e2 = targetRPM2 - rpm2;

  // Derivatives (on error)
  float de1 = (e1 - e1_prev) / dt;
  float de2 = (e2 - e2_prev) / dt;

  // Provisional control to test saturation (anti-windup gate)
  float u1_p = Kp*e1 + Ki*I1 + Kd*de1;
  float u2_p = Kp*e2 + Ki*I2 + Kd*de2;

  // Integrate only if not hard saturating in the same direction
  if (abs(u1_p) < 255) I1 += e1 * dt;
  if (abs(u2_p) < 255) I2 += e2 * dt;

  // Final control
  float u1_f = Kp*e1 + Ki*I1 + Kd*de1;
  float u2_f = Kp*e2 + Ki*I2 + Kd*de2;

  int u1 = clamp255((int)u1_f);
  int u2 = clamp255((int)u2_f);

  driveBoth(u1, u2);

  e1_prev = e1; e2_prev = e2;

  // Debug
  Serial.print("RPM1: "); Serial.print(rpm1, 2);
  Serial.print("  RPM2: "); Serial.print(rpm2, 2);
  Serial.print("  e1: "); Serial.print(e1, 1);
  Serial.print("  e2: "); Serial.print(e2, 1);
  Serial.print("  PWM1: "); Serial.print(u1);
  Serial.print("  PWM2: "); Serial.println(u2);
}
