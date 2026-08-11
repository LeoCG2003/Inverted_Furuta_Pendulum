/*
  ===========================================================================
  FURUTA PENDULUM
  ===========================================================================
  HARDWARE SETUP
  -------------------------------------------------------------------------------------
    - ESP32
    - AS5600 #1 (ARM)      → Wire  (SDA=18, SCL=19)
    - AS5600 #2 (PENDULUM) → Wire1 (SDA=21, SCL=22)
    - TB6612FNG: PWM=12, IN1=27, IN2=14, STBY=26
    - SSD1306 OLED 128×64 on Wire1 @ 0x3C

  DIRECTION CHECK — DO THIS FIRST
  -------------------------------------------------------------------------------------
    1. Push arm slowly in one direction → theta must INCREASE.
       If not → set MOTOR_DIR_INVERT = true.
    2. Lift pendulum toward upright → alpha must INCREASE toward 180.
       If not → set PEND_DIR_INVERT = true.
    3. Balance sign: nudge pendulum in +alpha direction → arm must go +theta.
       If not → set BALANCE_SIGN = -1.

  TUNING ORDER
  -------------------------------------------------------------------------------------
    Step 0: Direction check above.
    Step 1: Hardcode ALPHA_DOWN_OFFSET after first calibration print.
    Step 2: Swing-up. If stalling below 90° raise SWING_GAIN.
            If arriving too fast lower ENERGY_TARGET_MARGIN.
    Step 3: Balance. Gains are pre-tuned for a typical 255 mm / 50 g pendulum.
            If oscillating: lower K_ALPHA_DOT toward 0.07.
            If sluggish:    raise K_ALPHA toward 0.35.
            Keep K_ALPHA/K_THETA ratio > 8 at all times.
  ===========================================================================

*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// -----------------------------------------------------------------------
// PINS
// -----------------------------------------------------------------------
#define ARM_SDA  18
#define ARM_SCL  19
#define PEND_SDA 21
#define PEND_SCL 22

#define MOTOR_PWM  12
#define MOTOR_IN1  27
#define MOTOR_IN2  14
#define MOTOR_STBY 26

#define PWM_FREQ  20000
#define PWM_RES   10
#define PWM_MAX   1023

#define OLED_W    128
#define OLED_H     64
#define OLED_ADDR 0x3C
#define OLED_RESET  -1
Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire1, OLED_RESET);

// -----------------------------------------------------------------------
// AS5600
// -----------------------------------------------------------------------
#define AS5600_ADDR   0x36
#define REG_RAW_ANGLE 0x0C

// -----------------------------------------------------------------------
// GEOMETRY
// -----------------------------------------------------------------------
const float ARM_CENTER_DEG = 162.5f;
const float ARM_SOFT_LIMIT = 120.0f;


// Raw angle measured by the AS5600 hanging straight down
float ALPHA_DOWN_OFFSET = 177.0f;   // hardcode after first calibration print

bool  MOTOR_DIR_INVERT = true;
bool  PEND_DIR_INVERT  = false;
float BALANCE_SIGN     = 1.0f;      // set to -1 if balance law chases wrong direction

// -----------------------------------------------------------------------
// PHYSICAL PARAMETERS
// -----------------------------------------------------------------------
const float PEND_LEN_M   = 0.255f;
const float PEND_MASS_KG = 0.05f;
const float GRAVITY      = 9.81f;
const float I_PEND = (1.0f / 3.0f) * PEND_MASS_KG * PEND_LEN_M * PEND_LEN_M;
const float E_UPRIGHT = 2.0f * PEND_MASS_KG * GRAVITY * PEND_LEN_M;

// -----------------------------------------------------------------------
// VELOCITY ESTIMATOR PARAMETERS
// -----------------------------------------------------------------------
// Balance uses N=2 (8 ms, less lag for D term).
// Swing-up uses N=4 (16 ms, more noise suppression — D term not critical there).
// vel_window is set at every mode transition and drives the accumulator.
const int N_VEL_TICKS_BALANCE = 2;   // 8 ms window during balance
const int N_VEL_TICKS_SWINGUP = 4;   // 16 ms window during swing-up
int vel_window = N_VEL_TICKS_SWINGUP; // active window length (runtime)

// IIR smoothing on the averaged rate. Slightly more aggressive during balance
// because the shorter window is inherently noisier — the IIR compensates.
const float VEL_IIR_ALPHA_DOT_BAL  = 0.45f;  // balance: tighter IIR to cope with N=2 noise
const float VEL_IIR_ALPHA_DOT_SWING= 0.35f;  // swing-up: original
const float VEL_IIR_THETA_DOT      = 0.50f;  // arm: unchanged

// -----------------------------------------------------------------------
// SWING-UP GAINS
// -----------------------------------------------------------------------
float SWING_KICK           = 0.28f;
float KICK_PERIOD_MS       = 380.0f;
float KICK_EXIT_RATE       = 15.0f;
float SWING_GAIN           = 0.65f;
float PUMP_NORM            = 80.0f;
float ENERGY_TARGET_MARGIN = 1.08f;
float SWINGUP_MAX_PWM_FRAC = 0.60f;

// -----------------------------------------------------------------------
// TWO-STAGE CAPTURE WINDOW
// -----------------------------------------------------------------------
float CAPTURE_ANGLE_GATE1_DEG   = 25.0f;
float CAPTURE_ANGLE_GATE2_DEG   = 20.0f;
float CAPTURE_RATE_GATE2_DEG_S  = 80.0f;

const unsigned long BALANCE_ASSIST_TIMEOUT_MS = 200;
const unsigned long BALANCE_BLEND_MS = 25; 

float RELEASE_ANGLE_DEG = 28.0f;  // if the pendulum passes this angle it let it fall

// -----------------------------------------------------------------------
// BALANCE GAINS
// -----------------------------------------------------------------------
float K_ALPHA           = 0.28f;   // was 0.20
float K_ALPHA_DOT       = 0.15f;   // raised again — 0.10 still too weak vs P term ¯\_(ツ)_/¯
float K_THETA           = 0.025f; 
float K_THETA_DOT       = 0.005f;
float BALANCE_GAIN_NORM = 1.0f;

const float ARM_TERM_CLAMP = 0.10f;

// -----------------------------------------------------------------------
// SOFT-LIMIT BRAKING
// -----------------------------------------------------------------------
float SOFT_LIMIT_RAMP_FRAC = 0.65f;
float SOFT_LIMIT_BRAKE_MAX = 0.40f;

// -----------------------------------------------------------------------
// SAFETY
// -----------------------------------------------------------------------
float MOTOR_MAX_PWM_FRAC = 0.80f;
const unsigned long LOOP_DT_TARGET_US = 4000;

const float MAX_VALID_STEP_DEG = 270.0f;

// -----------------------------------------------------------------------
// SWING-UP SLEW
// -----------------------------------------------------------------------
float SWING_CMD_SLEW = 0.08f;

// =======================================================================
// STATE
// =======================================================================
enum ControlMode {
  MODE_IDLE,
  MODE_SWINGUP,
  MODE_BALANCE_ASSIST,
  MODE_BALANCE,
  MODE_FAULT
};
ControlMode mode = MODE_IDLE;

float theta = 0;
float alpha = 0;

float theta_dot = 0;
float alpha_dot = 0;

float  arm_acc_pos  = 0;
float  pend_acc_pos = 0;
int    vel_tick     = 0;
float  arm_pos_at_start  = 0;
float  pend_pos_at_start = 0;

float prev_arm_deg_unwrapped  = 0;
float prev_pend_deg_unwrapped = 0;
unsigned long prev_time_us = 0;

unsigned long assist_start_ms  = 0;
unsigned long balance_start_ms = 0;
float         blend_frac       = 0.0f;

float best_balance_sec    = 0;
float current_balance_sec = 0;

static int kickSign = 1;
static unsigned long kickLastFlip = 0;
static bool kickReset = false;

bool  calibrated = false;
float g_lastCmd  = 0;

// =======================================================================
// AS5600
// =======================================================================
uint16_t readAS5600Raw(TwoWire &bus) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(REG_RAW_ANGLE);
  if (bus.endTransmission(false) != 0) return 0xFFFF;
  bus.requestFrom((int)AS5600_ADDR, 2);
  if (bus.available() < 2) return 0xFFFF;
  uint16_t hi = bus.read();
  uint16_t lo = bus.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

float readAS5600Deg(TwoWire &bus) {
  uint16_t raw = readAS5600Raw(bus);
  if (raw == 0xFFFF) return NAN;
  return raw * 360.0f / 4096.0f;
}

// =======================================================================
// ANGLE HELPERS
// =======================================================================
float unwrap(float new_deg, float prev_unwrapped) {
  float prev_mod = fmod(prev_unwrapped, 360.0f);
  if (prev_mod < 0) prev_mod += 360.0f;
  float diff = new_deg - prev_mod;
  if (diff >  180.0f) diff -= 360.0f;
  if (diff < -180.0f) diff += 360.0f;
  return prev_unwrapped + diff;
}

float wrapTo180(float deg) {
  while (deg >  180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

// =======================================================================
// MOTOR DRIVER
// =======================================================================
void motorInit() {
  pinMode(MOTOR_IN1,  OUTPUT);
  pinMode(MOTOR_IN2,  OUTPUT);
  pinMode(MOTOR_STBY, OUTPUT);
  digitalWrite(MOTOR_STBY, HIGH);
  ledcAttach(MOTOR_PWM, PWM_FREQ, PWM_RES);
  ledcWrite(MOTOR_PWM, 0);
}

void motorWrite(float cmd) {
  if (MOTOR_DIR_INVERT) cmd = -cmd;
  cmd = constrain(cmd, -MOTOR_MAX_PWM_FRAC, MOTOR_MAX_PWM_FRAC);
  if      (cmd >  0.005f) { digitalWrite(MOTOR_IN1, HIGH); digitalWrite(MOTOR_IN2, LOW);  }
  else if (cmd < -0.005f) { digitalWrite(MOTOR_IN1, LOW);  digitalWrite(MOTOR_IN2, HIGH); }
  else                    { digitalWrite(MOTOR_IN1, LOW);  digitalWrite(MOTOR_IN2, LOW);  }
  ledcWrite(MOTOR_PWM, (int)(fabs(cmd) * PWM_MAX));
}

void motorStop()            { digitalWrite(MOTOR_IN1, LOW); digitalWrite(MOTOR_IN2, LOW); ledcWrite(MOTOR_PWM, 0); }
void motorBrakeAndDisable() { motorStop(); digitalWrite(MOTOR_STBY, LOW); }

// =======================================================================
// CALIBRATION
// =======================================================================
void calibratePendulumDown() {
  Serial.println("\n=== CALIBRATION ===");
  Serial.println("Hang pendulum STILL straight down. Sampling in 3s...");
  delay(3000);

  const int N = 100;
  float sum = 0; int got = 0;
  for (int i = 0; i < N; i++) {
    float d = readAS5600Deg(Wire1);
    if (!isnan(d)) { sum += d; got++; }
    delay(10);
  }

  if (got < N / 2) {
    Serial.println("CALIBRATION FAILED. Check wiring.");
    mode = MODE_FAULT;
    return;
  }

  ALPHA_DOWN_OFFSET = sum / got;
  calibrated = true;
  Serial.print("ALPHA_DOWN_OFFSET = ");
  Serial.print(ALPHA_DOWN_OFFSET, 3);
  Serial.println("  <-- hardcode this once stable");
  Serial.println("===================");
}

// =======================================================================
// SENSOR UPDATE WITH N-TICK VELOCITY AVERAGING
// =======================================================================
bool updateState(float dt) {
  float arm_deg  = readAS5600Deg(Wire);
  float pend_deg = readAS5600Deg(Wire1);
  if (isnan(arm_deg) || isnan(pend_deg)) return false;

  float arm_unwrapped = unwrap(arm_deg, prev_arm_deg_unwrapped);
  if (fabs(arm_unwrapped - prev_arm_deg_unwrapped) > MAX_VALID_STEP_DEG) {
    arm_unwrapped = prev_arm_deg_unwrapped;
  }
  theta = arm_unwrapped - ARM_CENTER_DEG;

  float pend_rel = pend_deg - ALPHA_DOWN_OFFSET;
  if (PEND_DIR_INVERT) pend_rel = -pend_rel;
  float pend_unwrapped = unwrap(fmod(pend_rel + 720.0f, 360.0f), prev_pend_deg_unwrapped);
  if (fabs(pend_unwrapped - prev_pend_deg_unwrapped) > MAX_VALID_STEP_DEG) {
    pend_unwrapped = prev_pend_deg_unwrapped;
  }
  alpha = wrapTo180(pend_unwrapped);
  if (alpha < 0) alpha += 360.0f;

  // use vel_window (mode-dependent) instead of fixed N_VEL_TICKS
  vel_tick++;
  if (vel_tick == 1) {
    arm_pos_at_start  = arm_unwrapped;
    pend_pos_at_start = pend_unwrapped;
  }
  if (vel_tick >= vel_window) {
    float window_dt = dt * vel_window;
    float raw_theta_dot = (arm_unwrapped  - arm_pos_at_start)  / window_dt;
    float raw_alpha_dot = (pend_unwrapped - pend_pos_at_start) / window_dt;

    // Use tighter IIR during balance to compensate for the shorter (noisier) window
    float iir_alpha = (mode == MODE_BALANCE)
                      ? VEL_IIR_ALPHA_DOT_BAL
                      : VEL_IIR_ALPHA_DOT_SWING;

    theta_dot = (1.0f - VEL_IIR_THETA_DOT) * theta_dot + VEL_IIR_THETA_DOT * raw_theta_dot;
    alpha_dot = (1.0f - iir_alpha)          * alpha_dot + iir_alpha          * raw_alpha_dot;

    vel_tick = 0;
  }

  prev_arm_deg_unwrapped  = arm_unwrapped;
  prev_pend_deg_unwrapped = pend_unwrapped;
  return true;
}

// =======================================================================
// SOFT-LIMIT BRAKING  (unchanged — returns brake command and blend factor)
// =======================================================================
void softLimitBrake(float &brakeCmd, float &blend) {
  float rampStart = ARM_SOFT_LIMIT * SOFT_LIMIT_RAMP_FRAC;
  float absTheta  = fabs(theta);
  if (absTheta <= rampStart) { brakeCmd = 0.0f; blend = 0.0f; return; }
  float t  = constrain((absTheta - rampStart) / (ARM_SOFT_LIMIT - rampStart), 0.0f, 1.0f);
  blend    = t;
  brakeCmd = -copysignf(1.0f, theta) * t * SOFT_LIMIT_BRAKE_MAX;
}

// =======================================================================
// SWING-UP  (FIX 3: wall-aware pump direction bias)
// =======================================================================
float computeSwingUp() {
  float alpha_rad = alpha * DEG_TO_RAD;
  float w         = alpha_dot * DEG_TO_RAD;

  float E        = 0.5f * I_PEND * w * w
                   + PEND_MASS_KG * GRAVITY * PEND_LEN_M * (1.0f - cosf(alpha_rad));
  float E_target = ENERGY_TARGET_MARGIN * E_UPRIGHT;
  float E_err    = E_target - E;

  float cmd = 0;

  if (kickReset) {
    kickSign     = 1;
    kickLastFlip = millis();
    kickReset    = false;
  }

  if (fabs(alpha_dot) < KICK_EXIT_RATE) {
    unsigned long now = millis();
    if (now - kickLastFlip >= (unsigned long)KICK_PERIOD_MS) {
      kickSign     = -kickSign;
      kickLastFlip = now;
    }
    cmd = SWING_KICK * kickSign;
  } else {
    float pump_dir  = alpha_dot * cosf(alpha_rad);
    float pump_mag  = constrain(fabs(pump_dir) / PUMP_NORM, 0.0f, 1.0f);
    float pump_sign = (pump_dir > 0) ? 1.0f : (pump_dir < 0 ? -1.0f : 0.0f);

    if (E_err > 0) {
      float scale = constrain(E_err / E_target, 0.15f, 1.0f);
      cmd = SWING_GAIN * pump_mag * pump_sign * scale;
    } else {
      cmd = -0.15f * SWING_GAIN * pump_mag * pump_sign;
    }
  }

  // When the arm is beyond 50% of the soft limit, progressively override
  // the pump with a wall-retreat command so the arm doesn't pile into the
  // limit while waiting for the next swing-up apex.
  float wall_frac = constrain(
    (fabs(theta) - ARM_SOFT_LIMIT * 0.50f) / (ARM_SOFT_LIMIT * 0.50f),
    0.0f, 1.0f);
  if (wall_frac > 0.05f) {
    float wall_bias = -copysignf(1.0f, theta) * wall_frac * 0.40f;
    cmd = cmd * (1.0f - wall_frac) + wall_bias;
  }
  cmd = constrain(cmd, -SWINGUP_MAX_PWM_FRAC, SWINGUP_MAX_PWM_FRAC);

  float brakeCmd, bBlend;
  softLimitBrake(brakeCmd, bBlend);
  cmd = cmd * (1.0f - bBlend) + brakeCmd * bBlend;

  return cmd;
}

// =======================================================================
// BALANCE-ASSIST  (between gate1 and gate2)
// =======================================================================
float computeBalanceAssist() {
  float arm_term = constrain(K_THETA * theta + K_THETA_DOT * theta_dot,
                             -ARM_TERM_CLAMP, ARM_TERM_CLAMP);
  float u = -arm_term;
  u = constrain(u, -0.3f, 0.3f);

  float brakeCmd, bBlend;
  softLimitBrake(brakeCmd, bBlend);
  u = u * (1.0f - bBlend) + brakeCmd * bBlend;
  return u;
}

// =======================================================================
// BALANCE 
// =======================================================================
float computeBalance() {
  float alpha_err = alpha - 180.0f;

  float pend_term = K_ALPHA * alpha_err + K_ALPHA_DOT * alpha_dot;

  float arm_term = constrain(K_THETA * theta + K_THETA_DOT * theta_dot,
                             -ARM_TERM_CLAMP, ARM_TERM_CLAMP);

  float u = BALANCE_SIGN * (pend_term - arm_term) / BALANCE_GAIN_NORM;
  u = constrain(u, -1.0f, 1.0f);
  u *= blend_frac;

  // The pendulum restoring force survives at every arm position.
  float brakeCmd, bBlend;
  softLimitBrake(brakeCmd, bBlend);
  u = constrain(u + brakeCmd * bBlend * 0.5f, -1.0f, 1.0f);

  return u;
}

// =======================================================================
// MODE SWITCHING 
// =======================================================================
void updateMode() {
  float alpha_err = fabs(alpha - 180.0f);
  unsigned long now = millis();

  switch (mode) {

    case MODE_SWINGUP:
      if (alpha_err < CAPTURE_ANGLE_GATE1_DEG) {
        mode = MODE_BALANCE_ASSIST;
        assist_start_ms = now;
        Serial.println(">>> SWINGUP -> BALANCE_ASSIST (gate1)");
      }
      break;

    case MODE_BALANCE_ASSIST:
      if (alpha_err < CAPTURE_ANGLE_GATE2_DEG
          && fabs(alpha_dot) < CAPTURE_RATE_GATE2_DEG_S) {

        mode = MODE_BALANCE;
        balance_start_ms = now;
        blend_frac = 0.0f;

        // reset velocity IIR (stale swing-up rates)
        // switch to tight velocity window for balance
        alpha_dot  = 0.0f;
        theta_dot  = 0.0f;
        vel_tick   = 0;
        vel_window = N_VEL_TICKS_BALANCE; 
        Serial.println(">>> BALANCE_ASSIST -> BALANCE (gate2) [IIR reset, N=2]");
      }
      else if (now - assist_start_ms > BALANCE_ASSIST_TIMEOUT_MS) {
        mode      = MODE_SWINGUP;
        kickReset = true;
        vel_window = N_VEL_TICKS_SWINGUP;  // wide window for swing-up
        vel_tick   = 0;
        Serial.println(">>> BALANCE_ASSIST -> SWINGUP (timeout)");
      }
      else if (alpha_err > CAPTURE_ANGLE_GATE1_DEG + 10.0f) {
        mode      = MODE_SWINGUP;
        kickReset = true;
        vel_window = N_VEL_TICKS_SWINGUP;  // FIX 5
        vel_tick   = 0;
        Serial.println(">>> BALANCE_ASSIST -> SWINGUP (escaped)");
      }
      break;

    case MODE_BALANCE: {
      float blend_elapsed = (float)(now - balance_start_ms);
      blend_frac = constrain(blend_elapsed / (float)BALANCE_BLEND_MS, 0.0f, 1.0f);

      current_balance_sec = (float)(now - balance_start_ms) / 1000.0f;
      if (current_balance_sec > best_balance_sec)
        best_balance_sec = current_balance_sec;

      // As the arm approaches the soft limit, tighten the release angle
      // so we hand off to swing-up (and wall-bias kick-back) before the
      // brake zone fully blinds the pendulum term.
      float wall_margin = constrain(fabs(theta) / ARM_SOFT_LIMIT, 0.0f, 1.0f);
      float effective_release = RELEASE_ANGLE_DEG * (1.0f - 0.5f * wall_margin);
      // ---- end FIX 4 -------------------------------------------------

      if (alpha_err > effective_release) {
        mode       = MODE_SWINGUP;
        kickReset  = true;
        vel_window = N_VEL_TICKS_SWINGUP;
        vel_tick   = 0;

        // ---- STRUCTURED LOSS REPORT ------------------------------------
        // Classify the failure mode from the state at the moment of loss.
        // Read this on Serial Monitor to guide gain tuning (see header).
        const char *diagnosis;
        if (current_balance_sec < 0.10f) {
          // Lost during blend-in — controller never had full authority
          diagnosis = "BLEND_LOSS";
        } else if (fabs(alpha_dot) > 40.0f
                   && ((alpha - 180.0f) * alpha_dot > 0)) {
          // alpha_err and alpha_dot same sign → pendulum falling fast unchecked
          diagnosis = "FAST_FALL";
        } else if (fabs(alpha_dot) > 25.0f
                   && ((alpha - 180.0f) * alpha_dot < 0)) {
          // alpha_err and alpha_dot opposite sign → controller overcorrected
          diagnosis = "OSCILLATING";
        } else {
          // Small alpha_dot, slow drift — P term losing to disturbance or arm
          diagnosis = "DRIFTING";
        }

        Serial.print("LOSS | hold=");
        Serial.print(current_balance_sec, 2);
        Serial.print("s | best=");
        Serial.print(best_balance_sec, 2);
        Serial.print("s | alpha_err=");
        Serial.print(alpha - 180.0f, 1);
        Serial.print(" | adot=");
        Serial.print(alpha_dot, 1);
        Serial.print(" | theta=");
        Serial.print(theta, 1);
        Serial.print(" | cmd=");
        Serial.print(g_lastCmd, 3);
        Serial.print(" | ");
        Serial.println(diagnosis);
        // ---- end LOSS REPORT -------------------------------------------
      }
      break;
    }

    default:
      break;
  }

  if (fabs(theta) > ARM_SOFT_LIMIT + 20.0f) {
    mode = MODE_FAULT;
    Serial.println("!!! ARM SOFT LIMIT EXCEEDED — FAULT");
  }
}

// =======================================================================
// SETUP
// =======================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  Wire.begin(ARM_SDA, ARM_SCL);
  Wire.setClock(400000);
  Wire1.begin(PEND_SDA, PEND_SCL);
  Wire1.setClock(400000);

  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("WARNING: OLED not found.");
  } else {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE); oled.setTextSize(1);
    oled.setCursor(0,  0); oled.println("FURUTA PENDULUM");
    oled.setCursor(0, 10); oled.println("v5");
    oled.display();
  }

  motorInit();
  motorStop();

  Serial.println("\n=== FURUTA PENDULUM v5 ===");
  Serial.println("gate2=80, K_ALPHA_DOT=0.15, dense BAL telemetry, LOSS REPORT.");
  Serial.println("Columns: theta, tdot, alpha, adot, alpha_err, hold_s, mode, cmd");
  Serial.print("E_UPRIGHT = "); Serial.print(E_UPRIGHT, 4); Serial.println(" J");
  Serial.println();
  Serial.println("DIRECTION CHECK:");
  Serial.println("  Push arm slowly -> theta must increase.");
  Serial.println("  Lift pendulum   -> alpha must approach 180.");
  Serial.println("  Balance sign    -> nudge pendulum +, arm must go +.");

  float a = readAS5600Deg(Wire);
  float p = readAS5600Deg(Wire1);
  if (isnan(a)) { Serial.println("ERROR: ARM AS5600 not responding!"); }
  if (isnan(p)) { Serial.println("ERROR: PEND AS5600 not responding!"); }

  if (isnan(a) || isnan(p)) {
    Serial.println("Halting: sensor failure.");
    mode = MODE_FAULT;
  } else {
    prev_arm_deg_unwrapped  = a;
    prev_pend_deg_unwrapped = 0;
    arm_pos_at_start        = a;
    pend_pos_at_start       = 0;
    kickLastFlip            = millis();

    calibratePendulumDown();

    prev_time_us = micros();
    if (calibrated) {
      mode = MODE_SWINGUP;
      Serial.println("OK. Starting SWING-UP.");
      Serial.println("theta, theta_dot, alpha, alpha_dot, alpha_err, hold_s, mode, cmd");
    }
  }
}

// =======================================================================
// OLED
// =======================================================================
void updateOled() {
  oled.clearDisplay();
  oled.fillRect(0, 0, OLED_W, 10, SSD1306_WHITE);
  oled.setTextColor(SSD1306_BLACK); oled.setTextSize(1);
  switch (mode) {
    case MODE_SWINGUP:        oled.setCursor(8, 1);  oled.print("SWING-UP MODE");    break;
    case MODE_BALANCE_ASSIST: oled.setCursor(8, 1);  oled.print("ASSIST (gate1)");   break;
    case MODE_BALANCE:        oled.setCursor(8, 1);  oled.print("BALANCING OK");     break;
    case MODE_FAULT:          oled.setCursor(8, 1);  oled.print("!!  FAULT  !!");    break;
    default:                  oled.setCursor(8, 1);  oled.print("IDLE");             break;
  }
  oled.setTextColor(SSD1306_WHITE);

  auto drawBar = [&](int y, float val, float minV, float maxV,
                     const char *label, bool showSign) {
    oled.setCursor(0, y); oled.print(label);
    char buf[10];
    if (showSign) snprintf(buf, sizeof(buf), "%+6.1f", val);
    else          snprintf(buf, sizeof(buf), "%5.1f",  val);
    oled.setCursor(30, y); oled.print(buf); oled.print("\xf8");
    const int BX = 80, BW = 46, BH = 7;
    oled.drawRect(BX, y, BW, BH, SSD1306_WHITE);
    int fill = (int)(constrain((val - minV) / (maxV - minV), 0.0f, 1.0f) * (BW - 2));
    if (fill > 0) oled.fillRect(BX + 1, y + 1, fill, BH - 2, SSD1306_WHITE);
    if (showSign) oled.drawFastVLine(BX + BW / 2, y, BH, SSD1306_WHITE);
  };

  drawBar(13, alpha - 180.0f, -180.0f, 180.0f, "Pend:", true);
  drawBar(26, theta, -ARM_SOFT_LIMIT, ARM_SOFT_LIMIT, "Arm :", true);

  oled.setCursor(0, 39);
  if (mode == MODE_SWINGUP || mode == MODE_BALANCE_ASSIST) {
    float arad = alpha * DEG_TO_RAD, w = alpha_dot * DEG_TO_RAD;
    float E    = 0.5f * I_PEND * w * w
                 + PEND_MASS_KG * GRAVITY * PEND_LEN_M * (1.0f - cosf(arad));
    int pct = (int)(100.0f * E / E_UPRIGHT);
    char buf[22];
    snprintf(buf, sizeof(buf), "E:%3d%% adot:%+5.0f", pct, alpha_dot);
    oled.print(buf);
  } else if (mode == MODE_BALANCE) {
    char buf[24];
    snprintf(buf, sizeof(buf), "%.1fs  best:%.1fs",
             current_balance_sec, best_balance_sec);
    oled.print(buf);
  }

  oled.setCursor(0, 52);
  char buf[22];
  snprintf(buf, sizeof(buf), "CMD:%+5.2f (%+3d%%)", g_lastCmd, (int)(g_lastCmd * 100));
  oled.print(buf);
  oled.display();
}

// =======================================================================
// MAIN LOOP
// =======================================================================
void loop() {
  unsigned long now_us  = micros();
  unsigned long elapsed = now_us - prev_time_us;
  if (elapsed < LOOP_DT_TARGET_US) return;

  float dt = elapsed / 1e6f;
  prev_time_us = now_us;

  if (mode == MODE_FAULT) {
    motorBrakeAndDisable();
    g_lastCmd = 0;
    Serial.println("FAULT: motor disabled. Power-cycle to recover.");
    delay(500);
    return;
  }

  if (!updateState(dt)) {
    Serial.println("SENSOR FAILURE -> FAULT");
    mode = MODE_FAULT;
    return;
  }

  updateMode();

  float cmd = 0;
  switch (mode) {
    case MODE_SWINGUP:        cmd = computeSwingUp();       break;
    case MODE_BALANCE_ASSIST: cmd = computeBalanceAssist(); break;
    case MODE_BALANCE:        cmd = computeBalance();       break;
    default:                  cmd = 0;                      break;
  }

  if (mode == MODE_SWINGUP) {
    float delta = constrain(cmd - g_lastCmd, -SWING_CMD_SLEW, SWING_CMD_SLEW);
    cmd = g_lastCmd + delta;
  }

  motorWrite(cmd);
  g_lastCmd = cmd;

  static uint8_t oledDiv = 0;
  if (++oledDiv >= 12) { oledDiv = 0; updateOled(); }

  // Telemetry: every tick during balance (4 ms) for diagnosis;
  // every 10 ticks (40 ms) during swing-up/assist to keep serial uncluttered.
  static uint8_t telDiv = 0;
  bool printNow = false;
  if (mode == MODE_BALANCE) {
    printNow = true;   // every tick — needed to see oscillation pattern
  } else {
    if (++telDiv >= 10) { telDiv = 0; printNow = true; }
  }

  if (printNow) {
    float alpha_err = alpha - 180.0f;
    const char *modeStr = (mode == MODE_SWINGUP)        ? "SWING"  :
                          (mode == MODE_BALANCE_ASSIST)  ? "ASSIST" :
                          (mode == MODE_BALANCE)         ? "BAL"    : "FAULT";
    Serial.print(theta, 2);               Serial.print(", ");
    Serial.print(theta_dot, 1);           Serial.print(", ");
    Serial.print(alpha, 2);               Serial.print(", ");
    Serial.print(alpha_dot, 1);           Serial.print(", ");
    Serial.print(alpha_err, 2);           Serial.print(", ");
    Serial.print(current_balance_sec, 2); Serial.print(", ");
    Serial.print(modeStr);                Serial.print(", ");
    Serial.println(cmd, 3);
  }
}