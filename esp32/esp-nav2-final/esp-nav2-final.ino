#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_idf_version.h>
#include <esp_err.h>
#if ESP_IDF_VERSION_MAJOR >= 5
#include <driver/pulse_cnt.h>
#else
#include <driver/pcnt.h>
#endif
#include <esp_arduino_version.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace amr {
inline bool finiteValue(float v) { return std::isfinite(v); }
inline float clamp(float v, float lo, float hi) {
  return std::fmax(lo, std::fmin(hi, v));
}
inline float approach(float current, float target, float delta) {
  if (!finiteValue(current)) return 0;
  if (!finiteValue(target) || !finiteValue(delta) || delta < 0) return current;
  return current + clamp(target - current, -delta, delta);
}
struct Wheels {
  float left, right;
};
inline Wheels inverseKinematics(float v, float w, float track,
                                float limit = 0.18f) {
  Wheels result = {0, 0};
  if (!finiteValue(v) || !finiteValue(w) || !finiteValue(track) ||
      !finiteValue(limit) || track <= 0 || limit <= 0)
    return result;
  result.left = v - 0.5f * track * w;
  result.right = v + 0.5f * track * w;
  if (!finiteValue(result.left) || !finiteValue(result.right))
    return Wheels{0, 0};
  const float largest =
      std::fmax(std::fabs(result.left), std::fabs(result.right));
  if (largest > limit) {
    result.left *= limit / largest;
    result.right *= limit / largest;
  }
  return result;
}
// Directional running feed-forward. The two V10.1 low-speed corrections are
// merged in this single continuous function; no dynamic friction state.
struct WheelTuning {
  float staticPwm = 5.7f, slopePwm = 280, kp = 240, ki = 720, kd = 2;
  float lowTrim = .20f, calBias = .35f;
};
constexpr float PWM_CAP = 75.f, I_LIMIT = 12.f;
constexpr float D_TAU = .12f;
constexpr float PWM_UP = 150.f, PWM_DOWN = 30.f, PWM_BRAKE_DOWN = 320.f;
inline float runningFF(const WheelTuning& t, float speed) {
  const float r = std::fabs(speed);
  if (r == 0) return 0;
  const float trim = std::fmin(t.lowTrim, .005f * t.slopePwm);
  const float bias = std::fmin(t.calBias, .020f * t.slopePwm);
  const float ramp = clamp(r / .010f, 0, 1);
  return t.staticPwm + t.slopePwm*r + ramp*(
      trim*clamp((.020f-r)/.005f,0,1) + bias*clamp((.040f-r)/.020f,0,1));
}
class WheelLoop {
 public:
  WheelTuning tuning;
  float pwm=0, integral=0, error=0, feedForward=0, proportional=0, derivative=0;
  bool reversing=false;
  float step(float reference, float measured, float dt, uint32_t nowMs,
             bool braking=false) {
    if (!finiteValue(reference) || !finiteValue(measured) || !finiteValue(dt) ||
        dt<=0 || !validTuning() || reference==0) {
      stop(nowMs); return 0;
    }
    const int direction=reference>0?1:-1;
    if (lastDirection_!=0 && direction!=lastDirection_) {
      stop(nowMs);
      if (uint32_t(nowMs-offSince_)<100) { reversing=true; return 0; }
    }
    reversing=false;
    const float actual=measured*direction;
    error=std::fabs(reference)-actual;
    feedForward=runningFF(tuning,reference);
    proportional=tuning.kp*error;
    // Filter derivative of measured speed (not derivative of reference).
    // First sample after stop/reversal initializes the measurement history.
    if (!hasMeasurement_) { lastMeasured_=actual; filteredDerivative_=0; hasMeasurement_=true; }
    const float alpha=dt/(D_TAU+dt);
    filteredDerivative_+=alpha*((actual-lastMeasured_)/dt-filteredDerivative_);
    lastMeasured_=actual;
    derivative=-tuning.kd*filteredDerivative_;
    const float base=feedForward+proportional+derivative;
    if (!finiteValue(base) || !finiteValue(error)) { stop(nowMs); return 0; }
    const float previous=std::fabs(pwm);
    const float lo=std::fmax(0.f,previous-(braking?PWM_BRAKE_DOWN:PWM_DOWN)*dt);
    const float hi=std::fmin(PWM_CAP,previous+PWM_UP*dt);
    // Conditional integration: respect both the PWM cap and applied slew.
    // A single I state; no integrator reset while tracking a nonzero reference.
    const float candidate=clamp(integral+tuning.ki*error*dt,-I_LIMIT,I_LIMIT);
    const float raw=base+candidate;
    const float limited=clamp(raw,lo,hi);
    if ((candidate-integral)*(raw-limited)<=0.f || std::fabs(raw-limited)<1e-5f)
      integral=candidate;
    const float magnitude=clamp(base+integral,lo,hi);
    pwm=direction*magnitude;
    if (magnitude>0) { outputOn_=true; lastDirection_=direction; }
    else cut(nowMs);
    return pwm;
  }
  void stop(uint32_t nowMs) {
    cut(nowMs);
    integral=error=feedForward=proportional=derivative=0;
    lastMeasured_=filteredDerivative_=0; hasMeasurement_=false; reversing=false;
  }
  // Final hardware commutation guard can veto duty. Do not retain I or D
  // from a tick that was not applied. Preserve direction timing protection.
  void acceptApplied(float applied, uint32_t nowMs) {
    if (pwm!=0 && applied==0) stop(nowMs);
    pwm=applied;
  }
 private:
  int lastDirection_=0;
  uint32_t offSince_=0;
  bool outputOn_=false, hasMeasurement_=false;
  float lastMeasured_=0, filteredDerivative_=0;
  void cut(uint32_t nowMs) {
    if (outputOn_) { offSince_=nowMs; outputOn_=false; }
    pwm=0;
  }
  bool validTuning() const {
    return finiteValue(tuning.staticPwm)&&tuning.staticPwm>=0 &&
      finiteValue(tuning.slopePwm)&&tuning.slopePwm>=0 &&
      finiteValue(tuning.kp)&&tuning.kp>=0 && finiteValue(tuning.ki)&&tuning.ki>=0 &&
      finiteValue(tuning.kd)&&tuning.kd>=0 && finiteValue(tuning.lowTrim)&&tuning.lowTrim>=0 &&
      finiteValue(tuning.calBias)&&tuning.calBias>=0;
  }
};
class SpeedWindow {
 public:
  void reset() {
    index_ = count_ = 0;
    for (std::size_t i = 0; i < 5; ++i) distance_[i] = duration_[i] = 0;
  }
  float update(float distanceDeltaM, float dt) {
    if (!finiteValue(distanceDeltaM) || !finiteValue(dt) || dt <= 0) {
      reset();
      return 0;
    }
    distance_[index_] = distanceDeltaM;
    duration_[index_] = dt;
    index_ = (index_ + 1) % 5;
    if (count_ < 5) ++count_;
    float distance = 0, seconds = 0;
    for (std::size_t i = 0; i < count_; ++i) {
      distance += distance_[i];
      seconds += duration_[i];
    }
    return seconds > 0 ? distance / seconds : 0;
  }

 private:
  float distance_[5] = {}, duration_[5] = {};
  std::size_t index_ = 0, count_ = 0;
};
}  // namespace amr

// Explicit forward-declared types for Arduino IDE sketch preprocessing.
struct EncSnap;
void capture(EncSnap &out);

#define L_RPWM 25
#define L_LPWM 26
#define L_EN 27
#define R_RPWM 13
#define R_LPWM 14
#define R_EN 23
#define L_A 34
#define L_B 35
#define R_A 32
#define R_B 33
#define LIFT_RPWM 18
#define LIFT_LPWM 19
#define LIFT_EN 21
#define LIFT_TOP_PIN 22
#define LIFT_BOTTOM_PIN 4
// MPU6050, gyro yaw/odometry fusion; 3.3V only, common GND.
#define IMU_SDA 16
#define IMU_SCL 17

// ================================================================
// NGUON THAM SO DIEU KHIEN: CODE .INO (KHONG GHI DE BANG NVS)
// Gia tri trong file la gia tri dung khi BOOT; lenh Serial chi thu
// tam thoi trong phien, muon luu thi sua code va nap lai.
// CHI AP DUNG CHO THAM SO TRUYEN DONG; KHONG DOI LOGIC LIFT/IMU.
// ================================================================
static const bool DRIVE_TUNING_FROM_CODE = true;

static const uint8_t PWM_PIN[6] = { L_RPWM, L_LPWM, R_RPWM, R_LPWM, LIFT_RPWM, LIFT_LPWM };
static const uint8_t EN_PIN[2] = { L_EN, R_EN };
static const uint8_t ENC_A[2] = { L_A, R_A }, ENC_B[2] = { L_B, R_B };
static const bool MOTOR_INVERT[2] = { true, false };
static float cpr4[2][2] = { { 1977.88f, 1980.16f }, { 1975.28f, 1978.92f } };
static bool cprVerified[2][2] = { { true, true }, { true, true } };
static int dirSlot(int direction) {
  return direction >= 0 ? 0 : 1;
}
static float getCPR(int wheel, int direction) {
  return cpr4[wheel][dirSlot(direction)];
}

static const float WHEEL_DIAM_MM = 65.0f;
static const float MM_PER_REV = 3.14159265358979323846f * WHEEL_DIAM_MM;

static float edgeDistanceMm(int wheel, uint32_t plus, uint32_t minus) {
  return MM_PER_REV * ((float)plus / getCPR(wheel, +1) - (float)minus / getCPR(wheel, -1));
}

// Fixed tested V11.1 duty cap: 75%.
static const float pwmCap = 75.0f;
static const int PWM_HZ = 1000, PWM_BITS = 12;

static const uint32_t ARM_MS = 15000;
// Thoi gian giu phanh dien tu ngan mach (EN=HIGH, PWM=0) khi dung banh xe
static const uint32_t BRAKE_HOLD_MS = 220;

static bool pwmReady = true;

enum CargoMode : uint8_t {
  CARGO_UNKNOWN,
  CARGO_EMPTY,
  CARGO_PICK_PENDING,
  CARGO_CARRY,
  CARGO_DROP_PENDING,
  CARGO_FAULT
};
static CargoMode cargoMode = CARGO_UNKNOWN;
static bool groundConfirmed = false;
static const char *cargoName() {
  switch (cargoMode) {
    case CARGO_EMPTY: return "EMPTY";
    case CARGO_PICK_PENDING: return "PICK_PENDING";
    case CARGO_CARRY: return "CARRY";
    case CARGO_DROP_PENDING: return "DROP_PENDING";
    case CARGO_FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}
static bool motionActive = false;
static bool armedShort = false, armedLong = false;
static uint32_t armAt = 0, lastStoppedAt = 0;

static const float TRACK_LAST_ENTERED_MM = 250.0f;
static float trackMm = TRACK_LAST_ENTERED_MM;

// ================== ESP32 HARDWARE PCNT (2 EDGES OF A) ===================
static bool encoderReady = false;
static bool encoderReadFault = false;
static const uint32_t PCNT_GLITCH_NS = 1000;
#if ESP_IDF_VERSION_MAJOR >= 5
static pcnt_unit_handle_t pcntUnit[2] = { nullptr, nullptr };
#else
static const pcnt_unit_t pcntUnit[2] = { PCNT_UNIT_0, PCNT_UNIT_1 };
#endif
static int32_t pcntPrevious[2] = { 0, 0 };
static int32_t ticks[2] = { 0, 0 };
static uint32_t plusA[2] = { 0, 0 }, minusA[2] = { 0, 0 };
static uint32_t pcntSnapMs = 0;

struct EncSnap {
  uint32_t sampleMs;
  int32_t count[2], q4[2];
  uint32_t plus[2], minus[2], b[2], invalid[2];
  uint32_t same[2], mismatch[2], rawIsr[2], rawPlus[2], rawMinus[2];
};

static bool encCheck(esp_err_t result, const char *step, int wheel) {
  if (result != ESP_OK) {
    Serial.printf("ERR_PCNT_INIT wheel=%c step=%s code=%d\n", wheel == 0 ? 'L' : 'R', step, (int)result);
    return false;
  }
  return true;
}

static bool setupHardwarePcnt() {
  for (int i = 0; i < 2; i++) {
#if ESP_IDF_VERSION_MAJOR >= 5
    pcnt_unit_config_t cfg = {};
    cfg.low_limit = -30000;
    cfg.high_limit = 30000;
    cfg.flags.accum_count = true;
    if (!encCheck(pcnt_new_unit(&cfg, &pcntUnit[i]), "new_unit", i)) return false;
    pcnt_chan_config_t chCfg = {};
    chCfg.edge_gpio_num = ENC_A[i];
    chCfg.level_gpio_num = ENC_B[i];
    pcnt_channel_handle_t ch = nullptr;
    if (!encCheck(pcnt_new_channel(pcntUnit[i], &chCfg, &ch), "new_channel", i)) return false;
    const pcnt_channel_edge_action_t rise = i == 0 ? PCNT_CHANNEL_EDGE_ACTION_INCREASE : PCNT_CHANNEL_EDGE_ACTION_DECREASE;
    const pcnt_channel_edge_action_t fall = i == 0 ? PCNT_CHANNEL_EDGE_ACTION_DECREASE : PCNT_CHANNEL_EDGE_ACTION_INCREASE;
    if (!encCheck(pcnt_channel_set_edge_action(ch, rise, fall), "edge_action", i)) return false;
    if (!encCheck(pcnt_channel_set_level_action(ch, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP), "level_action", i)) return false;
    pcnt_glitch_filter_config_t flt = {};
    flt.max_glitch_ns = PCNT_GLITCH_NS;
    if (!encCheck(pcnt_unit_set_glitch_filter(pcntUnit[i], &flt), "filter", i)) return false;
    if (!encCheck(pcnt_unit_add_watch_point(pcntUnit[i], 30000), "watch_high", i)) return false;
    if (!encCheck(pcnt_unit_add_watch_point(pcntUnit[i], -30000), "watch_low", i)) return false;
    if (!encCheck(pcnt_unit_enable(pcntUnit[i]), "enable", i)) return false;
    if (!encCheck(pcnt_unit_clear_count(pcntUnit[i]), "clear", i)) return false;
    if (!encCheck(pcnt_unit_start(pcntUnit[i]), "start", i)) return false;
#else
    pcnt_config_t cfg = {};
    cfg.pulse_gpio_num = ENC_A[i];
    cfg.ctrl_gpio_num = ENC_B[i];
    cfg.channel = PCNT_CHANNEL_0;
    cfg.unit = pcntUnit[i];
    cfg.pos_mode = i == 0 ? PCNT_COUNT_INC : PCNT_COUNT_DEC;
    cfg.neg_mode = i == 0 ? PCNT_COUNT_DEC : PCNT_COUNT_INC;
    cfg.lctrl_mode = PCNT_MODE_KEEP;
    cfg.hctrl_mode = PCNT_MODE_REVERSE;
    cfg.counter_h_lim = 30000;
    cfg.counter_l_lim = -30000;
    if (!encCheck(pcnt_unit_config(&cfg), "unit_config", i)) return false;
    if (!encCheck(pcnt_set_filter_value(pcntUnit[i], 80), "filter_value", i)) return false;
    if (!encCheck(pcnt_filter_enable(pcntUnit[i]), "filter_enable", i)) return false;
    if (!encCheck(pcnt_counter_clear(pcntUnit[i]), "clear", i)) return false;
    if (!encCheck(pcnt_counter_resume(pcntUnit[i]), "resume", i)) return false;
#endif
  }
  pcntPrevious[0] = pcntPrevious[1] = 0;
  return true;
}

static void resetEncoderCounters() {
  for (int i = 0; i < 2; i++) {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_err_t e = pcnt_unit_clear_count(pcntUnit[i]);
#else
    esp_err_t e = pcnt_counter_clear(pcntUnit[i]);
#endif
    if (e != ESP_OK) encoderReadFault = true;
    pcntPrevious[i] = 0;
    ticks[i] = 0;
    plusA[i] = minusA[i] = 0;
  }
}

void capture(EncSnap &out) {
  memset(&out, 0, sizeof(out));
  if (!encoderReady) {
    encoderReadFault = true;
    return;
  }
  for (int i = 0; i < 2; i++) {
    int32_t hardware = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    int c = 0;
    esp_err_t e = pcnt_unit_get_count(pcntUnit[i], &c);
    hardware = c;
#else
    int16_t c = 0;
    esp_err_t e = pcnt_get_counter_value(pcntUnit[i], &c);
    hardware = c;
    if (hardware >= 25000 || hardware <= -25000) encoderReadFault = true;
#endif
    if (e != ESP_OK) {
      encoderReadFault = true;
      return;
    }
    int32_t delta = hardware - pcntPrevious[i];
    pcntPrevious[i] = hardware;
    ticks[i] += delta;
    if (delta > 0) plusA[i] += (uint32_t)delta;
    else if (delta < 0) minusA[i] += (uint32_t)(-delta);
    out.count[i] = ticks[i];
    out.plus[i] = plusA[i];
    out.minus[i] = minusA[i];
  }
  out.sampleMs = millis();
  pcntSnapMs = out.sampleMs;
}
// ================== END HARDWARE PCNT ===================


// =================== MPU6050, NO EXTERNAL LIBRARY =====================
static const int IMU_Z_SIGN = 1;
// He so tinh chinh do nhay Gyro Z (mac dinh 1.0000f).
// Neu quay 360 do ngoai doi ma IMU bao 352 do -> dat 360/352 = 1.0227f
// Co the chinh nhanh qua Serial bang lenh: IMU SCALE <he_so>
static float imuGyroScale = 1.0000f;

static const uint32_t IMU_READ_MS = 10;
static const uint32_t IMU_BOOT_WARMUP_MS = 10000UL;
static const uint8_t IMU_BOOT_CAL_MAX_TRIES = 3;
static const uint32_t IMU_STALE_MS = 250;
static const uint32_t IMU_MOTION_MAX_AGE_MS = 100;
static bool imuHeadingFaultLatched = false;
static bool imuHoldEnabled = false;
static const bool REQUIRE_IMU_FOR_MOTION = true;
static const bool IMPORT_EXISTING_IMU_CCW_PASS = true;

struct ImuState {
  bool detected = false, calibrated = false, axisOK = false;
  uint8_t addr = 0;
  uint32_t lastAttemptMs = 0, lastGoodMs = 0, lastSampleUs = 0;
  uint32_t readFailures = 0, samples = 0;
  float biasDps = 0, rateDps = 0, yawDeg = 0, rawDps = 0;
  float lastCorrectedDps = 0;
  float axisStartDeg = 0;
} imu;

static uint32_t imuAxisSignature() {
  return 0xA6052026UL ^ ((uint32_t)IMU_SDA << 16) ^ ((uint32_t)IMU_SCL << 8) ^ (IMU_Z_SIGN > 0 ? 0x11UL : 0x22UL) ^ (uint32_t)imu.addr;
}
static bool imuAxisStored() {
  if (!imu.detected) return false;
  Preferences p;
  if (!p.begin("imu_setup", true)) return false;
  uint32_t saved = p.getUInt("axis_sig", 0);
  p.end();
  return saved == imuAxisSignature();
}
static bool imuImportConsumed() {
  Preferences p;
  if (!p.begin("imu_setup", false)) return true;
  const bool done = p.getBool("imported", false);
  p.end();
  return done;
}
static bool imuMarkImportConsumed() {
  Preferences p;
  if (!p.begin("imu_setup", false)) return false;
  const size_t n = p.putBool("imported", true);
  p.end();
  return n == 1;
}
static bool imuRememberAxis() {
  if (!imu.detected || !imu.calibrated || !imu.axisOK) return false;
  Preferences p;
  if (!p.begin("imu_setup", false)) return false;
  const uint32_t sig = imuAxisSignature();
  const size_t written = p.putUInt("axis_sig", sig);
  p.end();
  return written == sizeof(uint32_t);
}

static bool imuWrite8(uint8_t reg, uint8_t val) {
  if (!imu.addr) return false;
  Wire.beginTransmission(imu.addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool imuRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  if (!imu.addr) return false;
  Wire.beginTransmission(imu.addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imu.addr, (int)len) != (int)len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}
static bool imuReadRawZ(float &dps) {
  uint8_t b[2];
  if (!imuRead(0x47, b, 2)) return false;
  int16_t z = (int16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
  dps = (float)IMU_Z_SIGN * ((float)z / 131.0f) * imuGyroScale;
  return isfinite(dps);
}
static void imuBegin() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);  // Tang I2C len 400kHz giam thoi gian doc thanh ghi xuong <0.3ms
  Wire.setTimeOut(20);
  imu = ImuState{};
  for (uint8_t addr = 0x68; addr <= 0x69; addr++) {
    imu.addr = addr;
    uint8_t who = 0;
    if (imuRead(0x75, &who, 1) && (who == 0x68 || who == 0x69) && imuWrite8(0x6B, 0x01) &&  // Wake, gyro clock
        imuWrite8(0x1A, 0x03) &&                                                            // DLPF ~44 Hz gyro
        imuWrite8(0x1B, 0x00)) {                                                            // gyro +/-250 deg/s
      imu.detected = true;
      imu.lastGoodMs = millis();
      imu.lastSampleUs = micros();
      Serial.printf("IMU_FOUND addr=0x%02X SDA=%d SCL=%d type=MPU6050 auto_cal_if_axis_approved=1\n", addr, IMU_SDA, IMU_SCL);
      return;
    }
  }
  imu.addr = 0;
  imu.detected = false;
  Serial.println("WARN IMU_NOT_FOUND: check 3V3/GND/SDA16/SCL17; wheel motion locked");
}
static bool imuFresh() {
  return imu.detected && imu.calibrated && imu.lastGoodMs != 0 && (millis() - imu.lastGoodMs <= IMU_STALE_MS);
}
static bool imuHeadingSelected() {
  return imuHoldEnabled && imu.axisOK;
}
static bool imuHeadingHealthy() {
  return imuHeadingSelected() && !imuHeadingFaultLatched && imuFresh() && (millis() - imu.lastGoodMs <= IMU_MOTION_MAX_AGE_MS);
}
static void imuTick() {
  if (!imu.detected || !imu.calibrated) return;
  uint32_t nowMs = millis();
  if (nowMs - imu.lastAttemptMs < IMU_READ_MS) return;
  imu.lastAttemptMs = nowMs;

  float raw = 0.0f;
  if (!imuReadRawZ(raw) || fabsf(raw) > 249.0f) {
    imu.readFailures++;
    return;
  }
  uint32_t nowUs = micros();
  float dt = (imu.lastSampleUs != 0) ? (float)(nowUs - imu.lastSampleUs) * 1e-6f
                                     : (float)IMU_READ_MS * 0.001f;
  imu.lastSampleUs = nowUs;
  imu.lastGoodMs = nowMs;
  imu.samples++;
  imu.rawDps = raw;

  const float corrected = raw - imu.biasDps;
  if (dt > 0.20f || dt <= 0.0f) {
    imu.rateDps = corrected;
    imu.lastCorrectedDps = corrected;
    if (imuHoldEnabled) imuHeadingFaultLatched = true;
    return;
  }
  // Tich phan hinh thang tren van toc goc tuc thoi voi do phan giai micro-giay
  imu.yawDeg += 0.5f * (imu.lastCorrectedDps + corrected) * dt;
  imu.lastCorrectedDps = corrected;
  // Loc IIR dung cho van toc goc muot tren ban tin BASE
  imu.rateDps = 0.40f * corrected + 0.60f * imu.rateDps;
}

static bool imuCalibrate() {
  if (!imu.detected) {
    Serial.println("ERR_IMU_NOT_FOUND");
    return false;
  }
  imuHoldEnabled = false;
  imuHeadingFaultLatched = false;
  imu.calibrated = false;
  imu.axisOK = false;
  const int windows = 3, perWindow = 160;
  float windowMean[3] = { 0, 0, 0 }, windowStd[3] = { 0, 0, 0 };
  EncSnap before = {};
  if (encoderReady) capture(before);
  for (int w = 0; w < windows; w++) {
    float mean = 0.0f, M2 = 0.0f;
    for (int i = 1; i <= perWindow; i++) {
      float raw = 0;
      if (!imuReadRawZ(raw) || fabsf(raw) > 249.0f) {
        Serial.println("ERR_IMU_CAL_I2C_OR_RAW");
        return false;
      }
      float delta = raw - mean;
      mean += delta / i;
      M2 += delta * (raw - mean);
      delay(10);
    }
    windowMean[w] = mean;
    windowStd[w] = sqrtf(fmaxf(0.0f, M2 / (perWindow - 1)));
  }
  EncSnap after = {};
  if (encoderReady) {
    capture(after);
    if (before.count[0] != after.count[0] || before.count[1] != after.count[1]) {
      Serial.println("ERR_IMU_CAL_ENCODERS_MOVED");
      return false;
    }
  }
  const float drift = fmaxf(fabsf(windowMean[0] - windowMean[1]),
                            fmaxf(fabsf(windowMean[1] - windowMean[2]),
                                  fabsf(windowMean[0] - windowMean[2])));
  const float maxStd = fmaxf(windowStd[0], fmaxf(windowStd[1], windowStd[2]));
  const float mean = windowMean[2];
  if (maxStd > 0.25f || drift > 0.07f || fabsf(mean) > 20.0f) {
    Serial.printf("ERR_IMU_CAL_UNSTABLE bias=%.5f stddev=%.5f trend=%.5f keep_still=1\n",
                  mean, maxStd, drift);
    return false;
  }
  float verifyMean = 0.0f, verifyM2 = 0.0f;
  const int verifyN = 100;
  for (int i = 1; i <= verifyN; i++) {
    float raw = 0;
    if (!imuReadRawZ(raw) || fabsf(raw) > 249.0f) {
      Serial.println("ERR_IMU_CAL_VERIFY_I2C");
      return false;
    }
    float delta = raw - verifyMean;
    verifyMean += delta / i;
    verifyM2 += delta * (raw - verifyMean);
    delay(10);
  }
  const float verifyStd = sqrtf(fmaxf(0.0f, verifyM2 / (verifyN - 1)));
  if (verifyStd > 0.25f || fabsf(verifyMean - mean) > 0.07f) {
    Serial.printf("ERR_IMU_CAL_VERIFY_UNSTABLE bias=%.5f check=%.5f stddev=%.5f\n",
                  mean, verifyMean, verifyStd);
    return false;
  }
  if (encoderReady) {
    capture(after);
    if (before.count[0] != after.count[0] || before.count[1] != after.count[1]) {
      Serial.println("ERR_IMU_CAL_ENCODERS_MOVED");
      return false;
    }
  }
  imu.biasDps = verifyMean;
  imu.rateDps = imu.rawDps = imu.yawDeg = imu.axisStartDeg = 0.0f;
  imu.lastCorrectedDps = 0.0f;
  imu.readFailures = imu.samples = 0;
  imu.calibrated = true;
  imu.lastAttemptMs = 0;
  imu.lastGoodMs = millis();
  imu.lastSampleUs = micros();
  Serial.printf("OK_IMU_CAL bias_dps=%+.5f stddev_dps=%.5f drift_dps=%.5f scale=%.4f yaw=0\n",
                imu.biasDps, verifyStd, drift, imuGyroScale);
  return true;
}

static void imuStatus() {
  Serial.printf("IMU_STATUS detected=%d addr=0x%02X cal=%d axisOK=%d hold=%d fresh=%d yaw_deg=%+.3f gz_dps=%+.3f raw_dps=%+.3f bias_dps=%+.5f scale=%.4f age_ms=%lu failed_reads=%lu samples=%lu heading_fault=%d heading_source=%s\n",
                (int)imu.detected, imu.addr, (int)imu.calibrated, (int)imu.axisOK, (int)imuHoldEnabled, (int)imuFresh(),
                imu.yawDeg, imu.rateDps, imu.rawDps, imu.biasDps, imuGyroScale,
                (unsigned long)(millis() - imu.lastGoodMs), (unsigned long)imu.readFailures,
                (unsigned long)imu.samples, (int)imuHeadingFaultLatched,
                imuHeadingSelected() ? "FUSED_IMU_ENCODER" : "FUSION_NOT_READY");
}
// ==================== END MPU6050 ====================

void attachPwm(int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttach(PWM_PIN[channel], PWM_HZ, PWM_BITS)) pwmReady = false;
#else
  if (ledcSetup(channel, PWM_HZ, PWM_BITS) == 0) pwmReady = false;
  ledcAttachPin(PWM_PIN[channel], channel);
#endif
}
void writePwm(int channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWM_PIN[channel], duty);
#else
  ledcWrite(channel, duty);
#endif
}
void brakeWheel(int i) {
  // Phanh dien tu ngan mach tren BTS7960: EN=HIGH, RPWM=0, LPWM=0
  writePwm(i * 2, 0);
  writePwm(i * 2 + 1, 0);
  digitalWrite(EN_PIN[i], HIGH);
}
void offWheel(int i) {
  writePwm(i * 2, 0);
  writePwm(i * 2 + 1, 0);
  digitalWrite(EN_PIN[i], LOW);
}
void disableLift() {
  digitalWrite(LIFT_EN, LOW);
  writePwm(4, 0);
  writePwm(5, 0);
}
void offAll() {
  offWheel(0);
  offWheel(1);
  disableLift();
}
float boundf(float v, float lo, float hi) {
  return fmaxf(lo, fminf(hi, v));
}
void applyWheelPwm(int i, int direction, float pct) {
  pct = boundf(pct, 0.0f, pwmCap);
  int channel = i * 2 + (((direction == 1) != MOTOR_INVERT[i]) ? 0 : 1);
  writePwm(i * 2 + (channel == i * 2 ? 1 : 0), 0);
  writePwm(channel, (uint32_t)lroundf(pct * 4095.0f / 100.0f));
  digitalWrite(EN_PIN[i], pct > 0 ? HIGH : LOW);
}

struct Odom {
  bool begun;
  int32_t last[2];
  uint32_t lastPlus[2], lastMinus[2];
  float x, y, yaw, dL, dR, linearMps, angularRps, vLmmps, vRmmps;
  float fusedX, fusedY, fusedYaw, lastImuYawDeg;
  bool fusedImuActive;
  uint32_t lastMs;
} odom = {};

void updateOdom() {
  if (odom.begun && millis() - odom.lastMs < 20) return;

  EncSnap s;
  capture(s);
  if (encoderReadFault) {
    odom.fusedImuActive = false;
    return;
  }

  const uint32_t now = s.sampleMs;
  if (!odom.begun) {
    odom.begun = true;
    odom.last[0] = s.count[0];
    odom.last[1] = s.count[1];
    for (int i = 0; i < 2; i++) {
      odom.lastPlus[i] = s.plus[i];
      odom.lastMinus[i] = s.minus[i];
    }
    odom.lastMs = now;
    odom.lastImuYawDeg = imu.yawDeg;
    odom.fusedImuActive = false;
    return;
  }

  const uint32_t dtMs = now - odom.lastMs;
  if (!dtMs) return;

  const float dl = edgeDistanceMm(0,
                                  s.plus[0] - odom.lastPlus[0],
                                  s.minus[0] - odom.lastMinus[0]);
  const float dr = edgeDistanceMm(1,
                                  s.plus[1] - odom.lastPlus[1],
                                  s.minus[1] - odom.lastMinus[1]);

  for (int i = 0; i < 2; i++) {
    odom.last[i] = s.count[i];
    odom.lastPlus[i] = s.plus[i];
    odom.lastMinus[i] = s.minus[i];
  }
  odom.lastMs = now;

  odom.dL += dl;
  odom.dR += dr;

  const float ds = 0.5f * (dl + dr);  // encoder translation only
  const float dthetaEncoder = trackMm > 0.0f ? (dr - dl) / trackMm : 0.0f;

  // RAW ENCODER ODOM: diagnostic/reference only. Never used as control pose.
  odom.x += ds * cosf(odom.yaw + 0.5f * dthetaEncoder);
  odom.y += ds * sinf(odom.yaw + 0.5f * dthetaEncoder);
  odom.yaw += dthetaEncoder;
  odom.angularRps = dthetaEncoder * 1000.0f / (float)dtMs;

  odom.linearMps = ds / (float)dtMs;
  odom.vLmmps = dl * 1000.0f / (float)dtMs;
  odom.vRmmps = dr * 1000.0f / (float)dtMs;

  // AUTHORITATIVE ODOM = encoder translation + IMU yaw.
  // There is deliberately NO encoder-yaw fallback here.
  odom.fusedImuActive = false;

  if (!imuHeadingSelected()) {
    odom.lastImuYawDeg = imu.yawDeg;
    return;
  }

  if (!imuHeadingHealthy()) {
    imuHeadingFaultLatched = true;
    odom.lastImuYawDeg = imu.yawDeg;
    return;
  }

  const float imuDelta =
    (imu.yawDeg - odom.lastImuYawDeg) * (3.14159265358979323846f / 180.0f);

  // A 20 ms odom step can never legitimately jump ~28.6 deg at this robot speed.
  if (!isfinite(imuDelta) || fabsf(imuDelta) >= 0.50f) {
    imuHeadingFaultLatched = true;
    odom.lastImuYawDeg = imu.yawDeg;
    return;
  }

  odom.fusedYaw += imuDelta;
  odom.fusedX += ds * cosf(odom.fusedYaw - 0.5f * imuDelta);
  odom.fusedY += ds * sinf(odom.fusedYaw - 0.5f * imuDelta);
  odom.lastImuYawDeg = imu.yawDeg;
  odom.fusedImuActive = true;
}

void resetOdom() {
  EncSnap s;
  capture(s);
  odom = {};
  odom.begun = true;
  odom.last[0] = s.count[0];
  odom.last[1] = s.count[1];
  for (int i = 0; i < 2; i++) {
    odom.lastPlus[i] = s.plus[i];
    odom.lastMinus[i] = s.minus[i];
  }
  odom.lastMs = s.sampleMs;
  odom.lastImuYawDeg = imu.yawDeg;
  // Reset pose is zero. Fusion becomes valid on the next healthy IMU+encoder update.
  odom.fusedX = 0.0f;
  odom.fusedY = 0.0f;
  odom.fusedYaw = 0.0f;
  odom.fusedImuActive = false;
}

void printOdom() {
  updateOdom();
  Serial.printf(
    "ODOM fused_x_m=%+.5f fused_y_m=%+.5f fused_yaw_deg=%+.3f fused_valid=%d "
    "v_mps=%+.4f imu_w_radps=%+.4f L_m=%+.5f R_m=%+.5f vL_mmps=%+.2f vR_mmps=%+.2f "
    "raw_enc_x_m=%+.5f raw_enc_y_m=%+.5f raw_enc_yaw_deg=%+.3f raw_enc_w_radps=%+.4f "
    "track_mm=%.1f imu_cal=%d imu_gyro_z_dps=%+.3f imu_yaw_deg=%+.3f\n",
    odom.fusedX / 1000.0f,
    odom.fusedY / 1000.0f,
    odom.fusedYaw * 180.0f / 3.14159265358979323846f,
    (int)odom.fusedImuActive,
    odom.fusedImuActive ? odom.linearMps : 0.0f,
    odom.fusedImuActive ? imu.rateDps * (3.14159265358979323846f / 180.0f) : 0.0f,
    odom.dL / 1000.0f,
    odom.dR / 1000.0f,
    odom.vLmmps,
    odom.vRmmps,
    odom.x / 1000.0f,
    odom.y / 1000.0f,
    odom.yaw * 180.0f / 3.14159265358979323846f,
    odom.angularRps,
    trackMm,
    (int)imu.calibrated,
    imu.rateDps,
    imu.yawDeg);
}

struct LiftState {
  bool active, up, isMax, arm, isHome;
  bool sawLimit;
  uint32_t armMs, startMs, durationMs, stopMs, totalOnMs;
  uint32_t firstLimitMs;
} lift = {};

static const bool LIFT_EXTERNAL_LIMITS_INSTALLED = true;
static const bool LIFT_UP_ON_RPWM = true;
static const uint32_t LIFT_MAX_TIME_MS = 8000UL;
// Full strokes use the cylinder's internal cutoff, with a bounded
// extension after the first edge of the external position switch.
static const uint32_t LIFT_LIMIT_EXTRA_MS = 50UL;
static const uint32_t LIFT_TEST_MAX_MS = 400UL;
static const uint32_t LIFT_BETWEEN_MOVES_MS = 1200UL;
static const uint32_t LIFT_ARM_TTL_MS = 12000UL;
static const uint32_t LIFT_BRIDGE_HEARTBEAT_MS = 1100UL;
static uint32_t lastBridgeHeartbeatMs = 0;
static const bool LIFT_WIRING_APPROVED_IN_CODE = true;
static const uint32_t LIFT_LIMIT_TEST_DEBOUNCE_MS = 80UL;

struct LiftLimitTest {
  bool verified = false;
  bool topCandidate = false, bottomCandidate = false;
  bool topSampled = false, bottomSampled = false;
  bool topHighSeen = false, topLowSeen = false;
  bool bottomHighSeen = false, bottomLowSeen = false;
  uint32_t topChangeMs = 0, bottomChangeMs = 0;
} liftLimitTest;

enum StartupState : uint8_t {
  STARTUP_WAIT_COMMAND,
  STARTUP_HOMING,
  STARTUP_READY,
  STARTUP_FAULT
};
static StartupState startupState = STARTUP_WAIT_COMMAND;
static const char *startupName() {
  switch (startupState) {
    case STARTUP_WAIT_COMMAND: return "WAIT_TASK_COMMAND";
    case STARTUP_HOMING: return "HOMING_DOWN";
    case STARTUP_READY: return "READY";
    case STARTUP_FAULT: return "FAULT";
    default: return "WAIT_TASK_COMMAND";
  }
}

static void restoreLiftStartup() {
  disableLift();
  liftLimitTest.verified = false;
  cargoMode = CARGO_UNKNOWN;
  groundConfirmed = false;
  startupState = STARTUP_WAIT_COMMAND;
  if (!LIFT_EXTERNAL_LIMITS_INSTALLED || !LIFT_WIRING_APPROVED_IN_CODE) {
    startupState = STARTUP_FAULT;
    cargoMode = CARGO_FAULT;
    Serial.println("ERR_LIFT_SWITCH_CONFIG_DISABLED");
    return;
  }
  const bool top = digitalRead(LIFT_TOP_PIN) == HIGH;
  const bool bottom = digitalRead(LIFT_BOTTOM_PIN) == HIGH;
  if (top && bottom) {
    startupState = STARTUP_FAULT;
    cargoMode = CARGO_FAULT;
    Serial.println("ERR_LIFT_BOOT_BOTH_LIMITS_OPEN");
    return;
  }
  for (int k = 0; k < 12; k++) {
    delay(10);
    if ((digitalRead(LIFT_TOP_PIN) == HIGH) != top || (digitalRead(LIFT_BOTTOM_PIN) == HIGH) != bottom) {
      startupState = STARTUP_FAULT;
      cargoMode = CARGO_FAULT;
      Serial.println("ERR_LIFT_BOOT_UNSTABLE_LIMITS");
      return;
    }
  }
  liftLimitTest.verified = true;
  Serial.printf("OK_LIFT_INPUTS_STABLE config=CODE position=%s wait=SESSION_EMPTY\n",
                bottom ? "MIN" : top ? "MAX"
                                     : "BETWEEN_LIMITS");
}

static void sampleLiftLimits() {
  if (!LIFT_EXTERNAL_LIMITS_INSTALLED) return;
  if (lift.active || motionActive) return;
  const uint32_t now = millis();
  const bool top = digitalRead(LIFT_TOP_PIN) == HIGH;
  const bool bottom = digitalRead(LIFT_BOTTOM_PIN) == HIGH;
  if (!liftLimitTest.topSampled || top != liftLimitTest.topCandidate) {
    liftLimitTest.topSampled = true;
    liftLimitTest.topCandidate = top;
    liftLimitTest.topChangeMs = now;
  }
  if (!liftLimitTest.bottomSampled || bottom != liftLimitTest.bottomCandidate) {
    liftLimitTest.bottomSampled = true;
    liftLimitTest.bottomCandidate = bottom;
    liftLimitTest.bottomChangeMs = now;
  }
  if (now - liftLimitTest.topChangeMs >= LIFT_LIMIT_TEST_DEBOUNCE_MS) {
    if (top) liftLimitTest.topHighSeen = true;
    else liftLimitTest.topLowSeen = true;
  }
  if (now - liftLimitTest.bottomChangeMs >= LIFT_LIMIT_TEST_DEBOUNCE_MS) {
    if (bottom) liftLimitTest.bottomHighSeen = true;
    else liftLimitTest.bottomLowSeen = true;
  }
}

static void printLiftLimits() {
  Serial.printf("LIFT_LIMITS verified=%d top_open=%d bottom_open=%d "
                "top_low_seen=%d top_high_seen=%d bottom_low_seen=%d bottom_high_seen=%d "
                "meaning=HIGH_OPEN_OR_WIRE_BREAK LOW_NC_CLOSED approval=CODE\n",
                (int)liftLimitTest.verified,
                (int)(digitalRead(LIFT_TOP_PIN) == HIGH),
                (int)(digitalRead(LIFT_BOTTOM_PIN) == HIGH),
                (int)liftLimitTest.topLowSeen, (int)liftLimitTest.topHighSeen,
                (int)liftLimitTest.bottomLowSeen, (int)liftLimitTest.bottomHighSeen);
}

static bool liftPositionTopVerified() {
  return liftLimitTest.verified && digitalRead(LIFT_TOP_PIN) == HIGH && digitalRead(LIFT_BOTTOM_PIN) == LOW;
}
static bool liftPositionBottomVerified() {
  return liftLimitTest.verified && digitalRead(LIFT_BOTTOM_PIN) == HIGH && digitalRead(LIFT_TOP_PIN) == LOW;
}
static bool liftTopSwitch() {
  return LIFT_EXTERNAL_LIMITS_INSTALLED && digitalRead(LIFT_TOP_PIN) == HIGH;
}
static bool liftBottomSwitch() {
  return LIFT_EXTERNAL_LIMITS_INSTALLED && digitalRead(LIFT_BOTTOM_PIN) == HIGH;
}

void printLiftStatus() {
  const char *position = "UNKNOWN";
  if (!lift.active) {
    if (liftPositionTopVerified()) position = "TOP_CONFIRMED";
    else if (liftPositionBottomVerified()) position = "BOTTOM_CONFIRMED";
  }
  Serial.printf("LIFT_STATUS active=%d dir=%s arm=%d kind=%s elapsed_ms=%lu limit_ms=%lu "
                "session_on_ms=%lu budget_ms=DISABLED external_nc=%d top=%d bottom=%d "
                "internal_limit_feedback=UNAVAILABLE position=%s limits_verified=%d motor_enabled=%d\n",
                (int)lift.active, lift.active ? (lift.up ? "UP" : "DOWN") : "OFF", (int)lift.arm,
                lift.active ? (lift.isMax ? "MAX_TIMED" : "TEST_JOG") : "NONE",
                (unsigned long)(lift.active ? (millis() - lift.startMs) : 0),
                (unsigned long)(lift.active ? lift.durationMs : 0),
                (unsigned long)lift.totalOnMs,
                (int)LIFT_EXTERNAL_LIMITS_INSTALLED, (int)liftTopSwitch(), (int)liftBottomSwitch(),
                position, (int)liftLimitTest.verified, (int)lift.active);
  Serial.printf("STARTUP state=%s lift_config=CODE limits_ready=%d\n", startupName(), (int)liftLimitTest.verified);
  Serial.printf("LIFT_CARGO mode=%s wheel_ready=%d\n", cargoName(),
                (int)((cargoMode == CARGO_EMPTY || cargoMode == CARGO_CARRY) && liftLimitTest.verified && ((cargoMode == CARGO_EMPTY && liftPositionBottomVerified()) || (cargoMode == CARGO_CARRY && liftPositionTopVerified()))));
}

void liftStop(const char *reason) {
  const bool wasActive = lift.active;
  uint32_t elapsed = wasActive ? millis() - lift.startMs : 0;
  disableLift();
  lift.active = false;
  lift.arm = false;
  if (wasActive) {
    if (elapsed > UINT32_MAX - lift.totalOnMs) lift.totalOnMs = UINT32_MAX;
    else lift.totalOnMs += elapsed;
    lift.stopMs = millis();
    // updateLiftMotion supplies the endstop reason from one checked pair of GPIO samples.
    const bool topReached = lift.isMax && lift.up && liftLimitTest.verified &&
      strcmp(reason, "TOP_EXTERNAL_NC") == 0;
    const bool bottomReached = lift.isMax && !lift.up && liftLimitTest.verified &&
      strcmp(reason, "BOTTOM_EXTERNAL_NC") == 0;
    const char *action = lift.isHome ? "HOME" : lift.up ? "PICKUP"
                                                        : "DROP";
    if (topReached) {
      cargoMode = CARGO_PICK_PENDING;
    } else if (bottomReached) {
      cargoMode = lift.isHome ? CARGO_EMPTY : CARGO_DROP_PENDING;
      groundConfirmed = lift.isHome;
    } else {
      cargoMode = CARGO_FAULT;
      groundConfirmed = false;
      if (lift.isHome) startupState = STARTUP_FAULT;
    }
    armedShort = armedLong = false;
    lastStoppedAt = lift.stopMs;
    const char *position = topReached ? "TOP_CONFIRMED" : bottomReached ? "BOTTOM_CONFIRMED"
                                                                       : "UNKNOWN";
    Serial.printf("LIFT_STOP reason=%s direction=%s kind=%s elapsed_ms=%lu session_on_ms=%lu position=%s\n",
                  reason, lift.up ? "UP" : "DOWN", lift.isMax ? "MAX_TIMED" : "TEST_JOG",
                  (unsigned long)elapsed, (unsigned long)lift.totalOnMs, position);
    Serial.printf("LIFT_RESULT action=%s result=%s cargo=%s\n", action,
                  (topReached || bottomReached) ? position : "FAULT", cargoName());
    Serial.printf("LIFT_CARGO mode=%s wheel_ready=0\n", cargoName());
  }
}

void updateLiftMotion() {
  if (!lift.active) return;
  const uint32_t now = millis();
  const bool top = liftTopSwitch();
  const bool bottom = liftBottomSwitch();
  if (top && bottom) {
    liftLimitTest.verified = false;
    liftStop("ERR_BOTH_LIMITS_OPEN");
    return;
  }
  if (lastBridgeHeartbeatMs == 0 || now - lastBridgeHeartbeatMs > LIFT_BRIDGE_HEARTBEAT_MS) {
    liftStop("ERR_BRIDGE_HEARTBEAT_LOST");
    return;
  }

  const bool atTarget = lift.up ? top : bottom;
  const char *limitReason = lift.up ? "TOP_EXTERNAL_NC" : "BOTTOM_EXTERNAL_NC";
  if (atTarget && !lift.isMax) {
    liftStop(limitReason);
    return;
  }
  if (now - lift.startMs >= lift.durationMs) {
    if (lift.isMax) liftLimitTest.verified = false;
    liftStop(lift.isMax ? "ERR_LIMIT_TIMEOUT_NO_SWITCH" : "TEST_TIME_END");
    return;
  }
  if (atTarget && !lift.sawLimit) {
    lift.sawLimit = true;
    lift.firstLimitMs = now;
  }
  if (lift.sawLimit && now - lift.firstLimitMs >= LIFT_LIMIT_EXTRA_MS) {
    // liftStop disables the driver before sending the result to the Pi.
    liftStop(atTarget ? limitReason : "ERR_LIMIT_RELEASED_AT_STOP");
  }
}

void beginLift(bool up, bool full, uint32_t ms, bool autoHome = false) {
  if (autoHome) {
    if (startupState != STARTUP_WAIT_COMMAND || up || !full || cargoMode != CARGO_EMPTY) {
      Serial.println("ERR_HOME_REQUIRES_SESSION_EMPTY_WAIT_COMMAND");
      return;
    }
  } else if (startupState != STARTUP_READY) {
    Serial.println("ERR_LIFT_STARTUP_NOT_READY");
    return;
  }
  if (motionActive || lift.active) {
    Serial.println("ERR_LIFT_BUSY_WHEELS_OR_POSTSTOP");
    return;
  }
  if (!pwmReady) {
    Serial.println("ERR_LIFT_PWM_NOT_READY");
    return;
  }
  if (lastBridgeHeartbeatMs == 0 || millis() - lastBridgeHeartbeatMs > LIFT_BRIDGE_HEARTBEAT_MS) {
    Serial.println("ERR_LIFT_BRIDGE_HEARTBEAT_REQUIRED");
    return;
  }
  if (!LIFT_EXTERNAL_LIMITS_INSTALLED || !liftLimitTest.verified) {
    Serial.println("ERR_LIFT_SWITCH_INPUTS_NOT_READY");
    return;
  }
  if (full && !autoHome) {
    if (up && (cargoMode != CARGO_EMPTY || !liftPositionBottomVerified())) {
      Serial.println("ERR_LIFT_NEED_EMPTY_AT_BOTTOM");
      return;
    }
    if (!up && (cargoMode != CARGO_CARRY || !liftPositionTopVerified())) {
      Serial.println("ERR_LIFT_NEED_CARRY_AT_TOP");
      return;
    }
  } else if (!full && cargoMode != CARGO_EMPTY) {
    Serial.println("ERR_LIFT_TEST_NEEDS_EMPTY");
    return;
  }
  if (!full && (!lift.arm || millis() - lift.armMs > LIFT_ARM_TTL_MS)) {
    lift.arm = false;
    Serial.println("ERR_LIFT_TEST_ARM_FIRST");
    return;
  }
  if (lift.stopMs && millis() - lift.stopMs < LIFT_BETWEEN_MOVES_MS) {
    Serial.println("ERR_LIFT_REST_1200MS");
    return;
  }
  if (liftTopSwitch() && liftBottomSwitch()) {
    liftLimitTest.verified = false;
    startupState = STARTUP_FAULT;
    cargoMode = CARGO_FAULT;
    Serial.println("ERR_LIFT_BOTH_LIMITS_OPEN");
    return;
  }
  if ((up && liftTopSwitch()) || (!up && liftBottomSwitch())) {
    Serial.println(up ? "LIFT_ALREADY_AT_VERIFIED_EXTERNAL_LIMIT position=TOP_CONFIRMED" : "LIFT_ALREADY_AT_VERIFIED_EXTERNAL_LIMIT position=BOTTOM_CONFIRMED");
    return;
  }
  lift.arm = false;
  armedShort = armedLong = false;
  cargoMode = CARGO_UNKNOWN;
  groundConfirmed = false;
  offWheel(0);
  offWheel(1);
  disableLift();
  const bool useRPWM = (up == LIFT_UP_ON_RPWM);
  writePwm(useRPWM ? 4 : 5, 4095);
  lift.up = up;
  lift.isMax = full;
  lift.isHome = autoHome;
  lift.sawLimit = false;
  lift.startMs = millis();
  lift.durationMs = ms;
  lift.active = true;
  if (autoHome) startupState = STARTUP_HOMING;
  digitalWrite(LIFT_EN, HIGH);
  Serial.printf("LIFT_START direction=%s kind=%s duty=100pct failsafe_timeout_ms=%lu EN21=HIGH internal_switch_feedback=NONE external_NC=%d\n",
                up ? "UP" : "DOWN", full ? "MAX_TIMED" : "TEST_JOG", (unsigned long)ms,
                (int)LIFT_EXTERNAL_LIMITS_INSTALLED);
  Serial.printf("LIFT_ACCEPTED action=%s\n", autoHome ? "HOME" : up ? "PICKUP"
                                                                   : "DROP");
}

static void updateStartup() {
  if (startupState == STARTUP_HOMING && !lift.active) {
    if (cargoMode == CARGO_EMPTY && liftPositionBottomVerified()) {
      startupState = STARTUP_READY;
      Serial.println("OK_HOME_MIN_READY");
    } else {
      startupState = STARTUP_FAULT;
      cargoMode = CARGO_FAULT;
      Serial.println("ERR_HOME_FAILED");
    }
  }
}
// BUILD_PROFILE: V6_NAV_CONTINUOUS_4WAY_FF_ADAPTIVE_NO_TRACK_BRAKE
// ==================== END SUPERVISED LIFT ====================


// ================= NAV CONTINUOUS V11.1 FF + PID =================
// Orange Pi owns all motion goals. The two regulators below only follow NAV v,w.
static const uint32_t BASE_TELEM_MS = 50;
static const uint32_t NAV_DEADMAN_MS = 400;
static const float PI_V = 3.14159265358979323846f;
static const float MOTION_MAX_V = 0.16f;
static const float MOTION_MAX_W = 1.20f;
static const float NAV_MAX_WHEEL_SPEED = 0.18f; // Same common scaling as test2.
static const float NAV_HARD_WHEEL_SPEED_MPS = 0.18f;
static const float NAV_HARD_YAW_RATE_RPS = 0.40f;
static const float NAV_HARD_OVERSPEED_MULTIPLIER = 2.50f;
static bool navInhibited = false;
// Use one tuning per wheel for both directions.
static const amr::WheelTuning tuning[2] = {
    {0.0f,245.0f,75.0f,155.0f,1.0f,.20f,.35f},
    {0.0f,245.0f,75.0f,155.0f,1.0f,.40f,.45f}};

static amr::WheelLoop wheelLoop[2];
static amr::SpeedWindow speedWindow[2];

struct NavWheelOutput {
  int lastDirection = 0;
  uint32_t offSinceMs = 0;
  bool energized = false;
  float applied = 0;
};
static NavWheelOutput output[2];

struct NavDrive {
  bool active = false, nav = false;
  // Keep these fields false for BASE/STATUS wire compatibility.
  bool position = false, spin = false;
  float requestedV = 0, requestedW = 0, vRef = 0, wRef = 0;
  float measuredV[2] = {}, pwm[2] = {}, wheelRef[2] = {};
  uint32_t lastWheelPlus[2] = {}, lastWheelMinus[2] = {};
  uint32_t navLastRxMs = 0, lastOdomMs = 0, lastTelemMs = 0;
  uint32_t stoppedMs = 0;
  bool postPending = false, brakeHoldActive = false;
  float startFusedX = 0, startFusedY = 0, startYaw = 0;
  float cutDistance = 0, cutAngle = 0;
  char fault[48] = "NONE";
} motion;

static void navCoast(int i, uint32_t nowMs) {
  offWheel(i);
  if (output[i].energized) output[i].offSinceMs = nowMs;
  output[i].energized = false;
  output[i].applied = 0;
}
static void navDuty(int i, float duty, uint32_t nowMs) {
  if (!isfinite(duty) || fabsf(duty) < 0.0001f) {
    navCoast(i, nowMs);
    return;
  }
  const int direction = duty > 0 ? 1 : -1;
  if (output[i].lastDirection != 0 && direction != output[i].lastDirection) {
    navCoast(i, nowMs);
    if (uint32_t(nowMs-output[i].offSinceMs) < 100) return;
  }
  const float magnitude = amr::clamp(fabsf(duty), 0, amr::PWM_CAP);
  applyWheelPwm(i, direction, magnitude);
  output[i].energized = true;
  output[i].lastDirection = direction;
  output[i].applied = direction * magnitude;
}
static float poseYawRad() { return odom.fusedYaw; }
static float activeYawRateRps() { return imu.rateDps*(PI_V/180.0f); }
static float fusedTravelFromStart() {
  const float dx=(odom.fusedX-motion.startFusedX)*0.001f;
  const float dy=(odom.fusedY-motion.startFusedY)*0.001f;
  return dx*cosf(motion.startYaw)+dy*sinf(motion.startYaw);
}
static bool motorSubsystemBusy() { return lift.active; }
static void motionStop(const char *reason, bool clearNav = true) {
  const uint32_t now = millis();
  for (int i=0;i<2;++i) {
    wheelLoop[i].stop(now);
    navCoast(i,now);
  }
  if (motion.active) {
    motion.cutDistance = fusedTravelFromStart();
    motion.cutAngle = poseYawRad()-motion.startYaw;
    motion.stoppedMs = now;
    motion.postPending = true;
    motion.brakeHoldActive = true;
    brakeWheel(0);
    brakeWheel(1);
  }
  lastStoppedAt=now;
  motion.active=false;
  motionActive=false;
  motion.position=motion.spin=false;
  if (clearNav) motion.nav=false;
  motion.requestedV=motion.requestedW=motion.vRef=motion.wRef=0;
  motion.pwm[0]=motion.pwm[1]=0;
  motion.wheelRef[0]=motion.wheelRef[1]=0;
  snprintf(motion.fault,sizeof(motion.fault),"%s",reason);
  Serial.printf("MOTION_STOP reason=%s nav=%d\n",reason,(int)motion.nav);
}
static bool motionSafetyReady() {
  if (startupState != STARTUP_READY) return false;
  if (!pwmReady || !encoderReady || encoderReadFault || motorSubsystemBusy()) return false;
  if (!imuHeadingSelected()) return false;
  if (!imuHeadingHealthy()) return false;
  if (!odom.fusedImuActive) return false;
  if (!liftLimitTest.verified) return false;
  if (cargoMode == CARGO_EMPTY) return liftPositionBottomVerified();
  if (cargoMode == CARGO_CARRY) return liftPositionTopVerified();
  return false;
}
static void motionTelem() {
  const bool fused =
    imuHeadingSelected() && imuHeadingHealthy() && odom.fusedImuActive;

  const float x = odom.fusedX;
  const float y = odom.fusedY;
  const float yaw = odom.fusedYaw;
  const float v = fused ? odom.linearMps : 0.0f;
  const float w = fused ? imu.rateDps * (PI_V / 180.0f) : 0.0f;

  const float baseVL = motion.active ? motion.measuredV[0] : (odom.vLmmps * 0.001f);
  const float baseVR = motion.active ? motion.measuredV[1] : (odom.vRmmps * 0.001f);

  Serial.printf("BASE,%lu,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%d,%d\n",
                (unsigned long)millis(),
                x * 0.001f, y * 0.001f, yaw, v, w,
                baseVL, baseVR, motion.pwm[0], motion.pwm[1],
                (int)(motion.nav ? 1 : motion.position ? 2 : 0),
                (int)fused);


  if (motion.active) {
    const char *caseL = motion.wheelRef[0]>=0 ? "LF":"LB";
    const char *caseR = motion.wheelRef[1]>=0 ? "RF":"RB";
    // Keep old CTRL keys and append actual controller terms.
    Serial.printf("CTRL,%lu,reqV=%.5f,vRef=%.5f,reqW=%.5f,wRef=%.5f,refL=%.5f,refR=%.5f,vL=%.5f,vR=%.5f,pwmL=%.2f,pwmR=%.2f,caseL=%s,caseR=%s,kickL=0,kickR=0,accelKp=0.00,ffL=%.2f,ffR=%.2f,PL=%.2f,PR=%.2f,IL=%.2f,IR=%.2f,DL=%.2f,DR=%.2f\n",
      (unsigned long)millis(),motion.requestedV,motion.vRef,motion.requestedW,motion.wRef,
      motion.wheelRef[0],motion.wheelRef[1],motion.measuredV[0],motion.measuredV[1],
      motion.pwm[0],motion.pwm[1],caseL,caseR,
      wheelLoop[0].feedForward,wheelLoop[1].feedForward,
      wheelLoop[0].proportional,wheelLoop[1].proportional,
      wheelLoop[0].integral,wheelLoop[1].integral,
      wheelLoop[0].derivative,wheelLoop[1].derivative);
  }
}

static void motionUpdate() {
  const uint32_t now=millis();
  if (!motion.active) {
    if (motion.brakeHoldActive && now - motion.stoppedMs >= BRAKE_HOLD_MS) {
      // Finish the post-stop brake from the actual encoder / IMU rate,
      // not from a 220 ms timer alone. No extra goal correction is sent.
      const bool wheelsSettled = fabsf(odom.vLmmps) <= 3.0f &&
                                 fabsf(odom.vRmmps) <= 3.0f;
      const bool yawSettled = fabsf(activeYawRateRps()) <= 0.015f;
      if (wheelsSettled && yawSettled) {
        offWheel(0);
        offWheel(1);
        motion.brakeHoldActive = false;
      } else if (!imuFresh() || now - motion.stoppedMs >= 2000UL) {
        // Never hold an active electrical brake indefinitely on stale/noisy
        // sensors. Report an incomplete physical stop for later ROS checks.
        Serial.printf("WARN_POSTSTOP_NOT_SETTLED vL=%.2f vR=%.2f w=%.4f\n",
                      odom.vLmmps, odom.vRmmps, activeYawRateRps());
        offWheel(0);
        offWheel(1);
        motion.brakeHoldActive = false;
      } else {
        brakeWheel(0);
        brakeWheel(1);
      }
    }
    if (motion.postPending && !motion.brakeHoldActive &&
        now - motion.stoppedMs >= 700UL) {
      updateOdom();
      float dist = fusedTravelFromStart();
      float yaw = poseYawRad() - motion.startYaw;
      Serial.printf("MOTION_FINAL stop=%s distance_m=%+.4f target_m=%+.4f error_m=%+.4f yaw_deg=%+.2f target_deg=%+.2f coast_m=%+.4f coast_yaw_deg=%+.2f\n",
                    motion.fault, dist, 0.0f, dist - 0.0f,
                    yaw * 180.0f / PI_V, 0.0f * 180.0f / PI_V,
                    dist - motion.cutDistance, (yaw - motion.cutAngle) * 180.0f / PI_V);
      motion.postPending = false;
    }
    return;
  }

  if (now-motion.navLastRxMs > NAV_DEADMAN_MS) {
    motionStop("ERR_NAV_COMMAND_TIMEOUT");
    return;
  }
  // Preserve the original hardware-only NAV readiness check.
  if (!pwmReady || !encoderReady || encoderReadFault || lift.active) {
    motionStop("ERR_NAV_WHEEL_HARDWARE");
    return;
  }
  // updateOdom in loop() already takes the 20 ms encoder snapshot.
  // Use actual interval between those samples, rather than a second clock.
  const uint32_t dtMs=odom.lastMs-motion.lastOdomMs;
  if (!dtMs) return;
  const float dt=dtMs*0.001f;
  motion.lastOdomMs=odom.lastMs;
  for (int i=0;i<2;++i) {
    const float ds=0.001f*edgeDistanceMm(i,
      odom.lastPlus[i]-motion.lastWheelPlus[i],
      odom.lastMinus[i]-motion.lastWheelMinus[i]);
    motion.lastWheelPlus[i]=odom.lastPlus[i];
    motion.lastWheelMinus[i]=odom.lastMinus[i];
    motion.measuredV[i]=speedWindow[i].update(ds,dt);
  }

  const amr::Wheels refs=amr::inverseKinematics(
      motion.requestedV,motion.requestedW,trackMm*0.001f,NAV_MAX_WHEEL_SPEED);
  motion.wheelRef[0]=refs.left;
  motion.wheelRef[1]=refs.right;
  // Report the actual twist after common wheel-limit scaling.
  motion.vRef=0.5f*(refs.left+refs.right);
  motion.wRef=(refs.right-refs.left)/(trackMm*0.001f);
  const bool pivotDrive=fabsf(motion.vRef)<=0.0015f && fabsf(motion.wRef)>0.005f;
  const float yawRateNow=activeYawRateRps();
  for (int i=0;i<2;++i) {
    const float ref=motion.wheelRef[i];
    // Existing high-runaway protection only. No normal overspeed brake,
    // startup kick, run-floor, self-learning FF, heading controller or new faults.
    const bool navRunaway=ref!=0.0f && (
      fabsf(motion.measuredV[i])>fmaxf(NAV_HARD_WHEEL_SPEED_MPS,
          NAV_HARD_OVERSPEED_MULTIPLIER*fabsf(ref)) ||
      (pivotDrive && fabsf(yawRateNow)>fmaxf(NAV_HARD_YAW_RATE_RPS,
          NAV_HARD_OVERSPEED_MULTIPLIER*fabsf(motion.wRef))));
    if (navRunaway) {
      wheelLoop[i].stop(now);
      navCoast(i,now);
      brakeWheel(i);
      motion.pwm[i]=0;
      static uint32_t lastNavRunawayReport=0;
      if (now-lastNavRunawayReport>=1000UL) {
        lastNavRunawayReport=now;
        Serial.printf("WARN_NAV_HARD_OVERSPEED wheel=%c v_meas=%.4f v_ref=%.4f gyro_w=%.4f cmd_w=%.4f\n",
            i==0?'L':'R',motion.measuredV[i],ref,yawRateNow,motion.wRef);
      }
      continue;
    }
    wheelLoop[i].tuning=tuning[i];
    const float duty=wheelLoop[i].step(ref,motion.measuredV[i],dt,now,false);
    navDuty(i,duty,now);
    wheelLoop[i].acceptApplied(output[i].applied,now);
    motion.pwm[i]=output[i].applied;
  }
  if (now-motion.lastTelemMs>=BASE_TELEM_MS) {
    motion.lastTelemMs=now;
    motionTelem();
  }
}

static bool navWheelHardwareReady() {
  return pwmReady && encoderReady && !encoderReadFault && !lift.active;
}
static void motionBeginNav() {
  if (motion.nav && motion.active) {
    Serial.printf("OK_NAV_MODE_ON deadman_ms=%lu v_limit=%.3f w_limit=%.3f\n",
        (unsigned long)NAV_DEADMAN_MS,MOTION_MAX_V,MOTION_MAX_W);
    return;
  }
  if (!navWheelHardwareReady()) {
    Serial.println("ERR_NAV_WHEEL_HARDWARE_NOT_READY");
    return;
  }
  updateOdom();
  const uint32_t now=millis();
  for (int i=0;i<2;++i) {
    wheelLoop[i].stop(now);
    navCoast(i,now);
    speedWindow[i].reset();
  }
  motion=NavDrive{};
  motion.nav=motion.active=true;
  motionActive=true;
  motion.startFusedX=odom.fusedX;
  motion.startFusedY=odom.fusedY;
  motion.startYaw=poseYawRad();
  motion.lastOdomMs=odom.lastMs;
  motion.lastTelemMs=motion.navLastRxMs=now;
  for (int i=0;i<2;++i) {
    motion.lastWheelPlus[i]=odom.lastPlus[i];
    motion.lastWheelMinus[i]=odom.lastMinus[i];
  }
  Serial.printf("OK_NAV_MODE_ON deadman_ms=%lu v_limit=%.3f w_limit=%.3f\n",
      (unsigned long)NAV_DEADMAN_MS,MOTION_MAX_V,MOTION_MAX_W);
}
static void motionNavCommand(float v, float w) {
  // MODE NAV OFF/STOP remains the explicit authority of Orange Pi.
  if (navInhibited || !motion.nav || !motion.active) {
    Serial.println("ERR_NAV_MODE_OFF");
    return;
  }
  // Validate the command packet, but do not plan or alter its path, yaw or range.
  if (!isfinite(v) || !isfinite(w)) {
    Serial.println("WARN_NAV_INVALID_NONFINITE_IGNORED");
    return;
  }
  // Preserve existing electrical/mechanical velocity envelope (not mission logic).
  if (fabsf(v) > MOTION_MAX_V || fabsf(w) > MOTION_MAX_W) {
    Serial.println("WARN_NAV_RANGE_IGNORED");
    return;
  }
  motion.navLastRxMs = millis();
  motion.requestedV = v;
  motion.requestedW = w;
}
void printCPR4() {
  Serial.printf("CAL4 L_F=%.4f(%s) L_B=%.4f(%s) R_F=%.4f(%s) R_B=%.4f(%s) mm_per_rev=%.4f\n",
                cpr4[0][0], cprVerified[0][0] ? "MEASURED" : "OLD_AVG_PLACEHOLDER",
                cpr4[0][1], cprVerified[0][1] ? "MEASURED" : "OLD_AVG_PLACEHOLDER",
                cpr4[1][0], cprVerified[1][0] ? "MEASURED" : "OLD_AVG_PLACEHOLDER",
                cpr4[1][1], cprVerified[1][1] ? "MEASURED" : "OLD_AVG_PLACEHOLDER", MM_PER_REV);
  Serial.println("INFO PCNT_A2X 4 CPR from manual 200-wheel-turn calibration (50 turns per direction); verify one marked physical wheel revolution before trusting distance.");
}

void printEnc() {
  EncSnap s;
  capture(s);
  Serial.printf("ENC_PCNT2X L=%ld R=%ld L_plus_sample=%lu L_minus_sample=%lu "
                "R_plus_sample=%lu R_minus_sample=%lu LA=%d LB=%d RA=%d RB=%d "
                "read_ok=%d\n",
                (long)s.count[0], (long)s.count[1],
                (unsigned long)s.plus[0], (unsigned long)s.minus[0],
                (unsigned long)s.plus[1], (unsigned long)s.minus[1],
                digitalRead(L_A), digitalRead(L_B), digitalRead(R_A), digitalRead(R_B),
                (int)!encoderReadFault);
  Serial.println("ENC_INFO PCNT edge=A_RISE_AND_FALL, direction=B_LEVEL; +/- grouped per snapshot; V6 invalid/duplicate flags NOT APPLICABLE.");
}

// ================= PCNT ONE-WHEEL TURN REFERENCE =================
struct OneRevMark {
  bool active = false;
  int wheel = 0, direction = 1;
  EncSnap base = {};
} revMark;

static bool wheelBusy() {
  return motion.active || lift.active;
}
void beginMark(int i, int dir) {
  if (wheelBusy()) {
    Serial.println("ERR_MARK_BUSY_MOTORS_MUST_BE_OFF");
    return;
  }
  if (!encoderReady || encoderReadFault) {
    Serial.println("ERR_MARK_PCNT_NOT_READY");
    return;
  }
  revMark = OneRevMark{};
  revMark.active = true;
  revMark.wheel = i;
  revMark.direction = dir;
  capture(revMark.base);
  Serial.printf("MARK_BEGIN wheel=%c dir=%c base=%ld reference_cpr=%.2f "
                "NOW_PHYSICALLY_TURN_EXACTLY_ONE_REV_THEN_MARK_READ\n",
                i == 0 ? 'L' : 'R', dir > 0 ? 'F' : 'B', (long)revMark.base.count[i], getCPR(i, dir));
  Serial.println("WARN MARK does NOT move the motor; turn by hand only if gearbox permits. "
                 "Do NOT force gears or manually move wheels while powered.");
}
void markRead() {
  if (wheelBusy()) {
    Serial.println("ERR_MARK_BUSY_MOTORS_MUST_BE_OFF");
    return;
  }
  if (!revMark.active) {
    Serial.println("ERR_MARK_FIRST_USE_MARK_L_F_OR_MARK_R_F");
    return;
  }
  EncSnap s;
  capture(s);
  const int i = revMark.wheel, d = revMark.direction;
  const int32_t raw = s.count[i] - revMark.base.count[i];
  const int32_t physicalSigned = raw * d;
  const float expected = getCPR(i, d);
  const float err = (float)physicalSigned - expected;
  const float pct = 100.0f * err / expected;
  const float inferredMm = (float)physicalSigned * MM_PER_REV / expected;
  Serial.printf("MARK_READ wheel=%c dir=%c measured_ticks=%ld expected_ticks=%.2f "
                "error_ticks=%+.2f error_pct=%+.2f inferred_mm=%.2f expected_one_rev_mm=%.2f "
                "status=%s PHYSICAL_REV_MUST_BE_VERIFIED\n",
                i == 0 ? 'L' : 'R', d > 0 ? 'F' : 'B', (long)physicalSigned, expected, err, pct,
                inferredMm, MM_PER_REV,
                physicalSigned <= 0 ? "WRONG_DIRECTION_OR_NO_MOTION" : (fabsf(pct) <= 3.0f ? "MATCH_WITHIN_3_PERCENT" : "CHECK_CPR_OR_MOTION"));
  revMark.active = false;
}
// ================= END ONE-WHEEL REFERENCE =================

static void loadDriveTuning() {
  // Khoi phuc imuGyroScale tu NVS neu da luu
  Preferences pImu;
  if (pImu.begin("imu_setup", true)) {
    float sc = pImu.getFloat("g_scale", imuGyroScale);
    if (isfinite(sc) && sc >= 0.85f && sc <= 1.15f) imuGyroScale = sc;
    pImu.end();
  }

  Serial.println("DRIVE_CONFIG source=CODE nvs_override=0 session_serial_only=1");
}
static bool saveDriveTuning() {
  Serial.println("DRIVE_TUNE_SESSION_ONLY: edit .ino and reflash to persist");
  return true;
}
void profile() {
  const auto &gains = tuning[0];
  Serial.printf("PROFILE_NAV controller=V11_1_FF_PID capPWM=%.1f speedKp=%.1f speedKi=%.1f speedKd=%.1f iLimit=%.2f pcntReady=%d config_source=CODE pwm_up=%.1f slew_down=%.1f brake_down=%.1f d_tau_s=%.3f\n",
    amr::PWM_CAP,gains.kp,gains.ki,gains.kd,amr::I_LIMIT,(int)encoderReady,
    amr::PWM_UP,amr::PWM_DOWN,amr::PWM_BRAKE_DOWN,amr::D_TAU);
  const char *labels[2][2]={{"LF","LB"},{"RF","RB"}};
  for (int i=0;i<2;++i) for (int d=0;d<2;++d) {
    const auto &t=tuning[i];
    Serial.printf("PROFILE_WHEEL %s Ks=%.3f Kv=%.3f Kp=%.3f Ki=%.3f Kd=%.3f lowTrim=%.3f calBias=%.3f CPR=%.2f\n",
      labels[i][d],t.staticPwm,t.slopePwm,t.kp,t.ki,t.kd,t.lowTrim,t.calBias,cpr4[i][d]);
  }
  Serial.printf("PROFILE_GEOMETRY track_mm=%.2f wheel_diameter_mm=%.2f gyro_scale=%.4f v_limit=%.3f w_limit=%.3f wheel_limit=%.3f\n",
    trackMm,WHEEL_DIAM_MM,imuGyroScale,MOTION_MAX_V,MOTION_MAX_W,NAV_MAX_WHEEL_SPEED);
}
void command(const char *cmd) {
  if (strcmp(cmd, "BRIDGE HEARTBEAT") == 0) {
    lastBridgeHeartbeatMs = millis();
    return;
  }

  // Compatibility with existing Bridge periodic polling. ESP32 has no
  // mission task state and never performs an autonomous SPIN target.
  if (strcmp(cmd, "TASK STATUS") == 0) {
    Serial.println("TASK_STATUS id=0 type=NONE state=IDLE");
    return;
  }
  if (strncmp(cmd, "TASK SPIN ", 10) == 0 ||
      strncmp(cmd, "TASK CANCEL ", 12) == 0 ||
      strncmp(cmd, "TASK CLEAR ", 11) == 0) {
    Serial.println("WARN_TASK_TARGET_UNSUPPORTED_USE_ORANGE_PI_CMD_VEL");
    return;
  }

  if (strcmp(cmd, "STOP") == 0 || strcmp(cmd, "LIFT STOP") == 0) {
    navInhibited = true;
    if (motion.active) motionStop("USER_STOP");
    if (lift.active) liftStop("USER_STOP");
    // Do not undo motionStop()'s active wheel brake with offAll().
    // SAFE OFF below remains the explicit all-output-disable command.
    disableLift();
    if (motion.brakeHoldActive) {
      brakeWheel(0);
      brakeWheel(1);
    } else {
      offWheel(0);
      offWheel(1);
    }
    lastStoppedAt = millis();
    armedShort = armedLong = false;
    lift.arm = false;
    Serial.println("OK_STOP");
    return;
  }
  if (strcmp(cmd, "SAFE OFF") == 0) {
    navInhibited = true;
    if (motion.active) motionStop("SAFE_OFF");
    if (lift.active) liftStop("SAFE_OFF");
    groundConfirmed = false;
    cargoMode = CARGO_UNKNOWN;
    armedShort = armedLong = lift.arm = false;
    offAll();
    Serial.println("OK_SAFE_OFF");
    return;
  }
  if (strcmp(cmd, "IMU AXIS FORGET") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_IMU_AXIS_FORGET_BUSY");
      return;
    }
    Preferences p;
    if (!p.begin("imu_setup", false)) {
      Serial.println("ERR_IMU_AXIS_NVS_OPEN");
      return;
    }
    p.remove("axis_sig");
    p.putBool("imported", true);
    p.end();
    imuHoldEnabled = false;
    imu.axisOK = false;
    imuHeadingFaultLatched = true;
    Serial.println("OK_IMU_AXIS_FORGOTTEN wheel_motion_locked_reverify_CCW");
    return;
  }
  if (strcmp(cmd, "IMU STATUS") == 0 || strcmp(cmd, "IMU") == 0) {
    imuTick();
    imuStatus();
    return;
  }
  {
    float sc = 0.0f;
    char tail = 0;
    if (sscanf(cmd, "IMU SCALE %f %c", &sc, &tail) == 1) {
      if (motion.active || lift.active) {
        Serial.println("ERR_IMU_SCALE_BUSY");
        return;
      }
      if (!isfinite(sc) || sc < 0.85f || sc > 1.15f) {
        Serial.println("ERR_IMU_SCALE_RANGE_0.85_TO_1.15");
        return;
      }
      imuGyroScale = sc;
      Preferences pImu;
      if (pImu.begin("imu_setup", false)) {
        pImu.putFloat("g_scale", imuGyroScale);
        pImu.end();
      }
      Serial.printf("OK_IMU_SCALE %.4f SAVED_NVS\n", imuGyroScale);
      return;
    }
  }
  if (strcmp(cmd, "IMU CAL") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_IMU_CAL_BUSY: stop all motors and wait for poststop");
      return;
    }
    offAll();
    Serial.println("IMU_CAL_START keep robot completely stationary for ~1 s");
    Serial.println("WARN_ODOM_RESET: calibrate before starting SLAM/Nav2 session");
    if (imuCalibrate()) {
      resetOdom();
      if (imuAxisStored()) {
        imu.axisOK = true;
        imuHoldEnabled = true;
        imuHeadingFaultLatched = false;
        odom.lastImuYawDeg = imu.yawDeg;
        odom.fusedImuActive = false;
        Serial.println("OK_IMU_AUTO_REENABLED_FUSED_ODOM restart_SLAM_after_odom_reset");
      } else {
        Serial.println("WARN_IMU_AXIS_NEEDS_ONE_TIME_APPROVAL");
      }
    }
    return;
  }
  if (strcmp(cmd, "IMU ZERO") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_IMU_ZERO_BUSY");
      return;
    }
    if (!imu.calibrated) {
      Serial.println("ERR_IMU_CAL_FIRST");
      return;
    }
    imu.yawDeg = imu.rateDps = imu.lastCorrectedDps = 0.0f;
    imu.axisStartDeg = 0.0f;
    imu.lastAttemptMs = imu.lastGoodMs = millis();
    imu.lastSampleUs = micros();
    if (imu.axisOK) {
      imuHoldEnabled = true;
      imuHeadingFaultLatched = false;
    }
    resetOdom();
    Serial.println("OK_IMU_ZERO yaw=0 odom=0 fused_imu_encoder_enabled=1");
    Serial.println("WARN_ODOM_RESET: restart SLAM/localization before navigation");
    return;
  }
  if (strcmp(cmd, "IMU AXIS OK") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_IMU_AXIS_BUSY");
      return;
    }
    if (!imuFresh() || imu.yawDeg < 5.0f || imu.yawDeg > 180.0f) {
      Serial.printf("ERR_IMU_AXIS_CCW_YAW_MUST_BE_POSITIVE_5_TO_180_DEG got=%+.2f\n", imu.yawDeg);
      return;
    }
    imu.axisOK = true;
    if (imuRememberAxis())
      Serial.println("OK_IMU_AXIS_APPROVAL_SAVED_NVS auto_enable_on_future_boot=1");
    else
      Serial.println("WARN_IMU_AXIS_NVS_SAVE_FAILED reverify_after_reboot=1");
    Serial.println("OK_IMU_AXIS_CCW_POSITIVE confirmed_by_operator; return robot to start, then IMU ZERO");
    return;
  }
  if (strcmp(cmd, "IMU HOLD OFF") == 0) {
    Serial.println("ERR_IMU_REQUIRED_HOLD_OFF_DISABLED");
    Serial.println("INFO wheel motion always requires fused IMU+encoder odometry");
    return;
  }

  if (strcmp(cmd, "IMU HOLD ON") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_IMU_HOLD_BUSY_STOP_MOTORS_FIRST");
      return;
    }
    if (!imu.axisOK || !imuFresh()) {
      Serial.println("ERR_IMU_HOLD_REQUIRES_CAL_AND_PHYSICAL_CCW_AXIS_OK");
      return;
    }

    imuHoldEnabled = true;
    imuHeadingFaultLatched = false;
    resetOdom();
    odom.lastImuYawDeg = imu.yawDeg;
    odom.fusedImuActive = false;
    Serial.println("OK_IMU_HOLD_ON FUSED_IMU_ENCODER odom_reset=1");
    Serial.println("WARN_ODOM_RESET: restart SLAM/localization before navigation");
    return;
  }

  if (strcmp(cmd, "MOTION STATUS") == 0) {
    Serial.printf("MOTION_STATUS active=%d nav=%d pose=%d spin=%d vref=%.4f wref=%.4f pwmL=%.2f pwmR=%.2f last_fault=%s amax=%.3f alpha=%.3f jerk=%.3f accel_kp=%.3f\n",
                  (int)motion.active, (int)motion.nav, (int)motion.position, (int)motion.spin,
                  motion.vRef, motion.wRef, motion.pwm[0], motion.pwm[1], motion.fault,
                  0.0f, 0.0f, 0.0f, 0.0f);
    return;
  }
  if (strcmp(cmd, "MODE NAV OFF") == 0) {
    navInhibited = true;
    if (motion.active) motionStop("NAV_OFF");
    else motion.nav = false;
    Serial.println("OK_NAV_MODE_OFF");
    return;
  }
  if (strcmp(cmd, "MODE NAV ON") == 0) {
    navInhibited = false;
    motionBeginNav();
    return;
  }
  {
    float v = 0, w = 0;
    char tail = 0;
    if (sscanf(cmd, "NAV %f %f %c", &v, &w, &tail) == 2) {
      motionNavCommand(v, w);
      return;
    }
  }
  // Bridge read-only polling is allowed during NAV, MOVE and SPIN.
  // Before this fix LIFT STATUS fell through to the motion.active guard,
  // emitted ERR_MOTION_ACTIVE_STOP_FIRST, and aborted the Orange Pi mission.
  if (strcmp(cmd, "LIFT STATUS") == 0) {
    printLiftStatus();
    return;
  }
  if (strcmp(cmd, "LIFT LIMITS") == 0 || strcmp(cmd, "LIFT LIMITS STATUS") == 0) {
    printLiftLimits();
    return;
  }
  if (strcmp(cmd, "ODOM") == 0) {
    printOdom();
    return;
  }
  if (strcmp(cmd, "ENC") == 0) {
    printEnc();
    return;
  }
  if (strcmp(cmd, "STATUS") == 0) {
    // Use the SAME full status shape as in idle, needed by Bridge.
    printLiftStatus();
    Serial.printf("STATUS motion_active=%d nav=%d position=%d spin=%d lift_active=%d "
                  "safe_empty=%d arm_short=%d arm_long=%d track_mm=%.1f yaw_valid=%d pwm_cap=%.1f cargo=%s\n",
                  (int)motion.active, (int)motion.nav, (int)motion.position, (int)motion.spin, (int)lift.active,
                  (int)groundConfirmed, (int)armedShort, (int)armedLong,
                  trackMm, (int)(trackMm > 0), pwmCap, cargoName());
    imuStatus();
    Serial.printf("STARTUP_STATUS state=%s imu_ready=%d lift_verified=%d cargo=%s\n",
                  startupName(), (int)imuHeadingHealthy(), (int)liftLimitTest.verified, cargoName());
    return;
  }
  if (motion.active) {
    // No false ESP32 bridge FAULT for irrelevant legacy commands during NAV.
    // Do not execute tuning, lift actuation or autonomous MOVE/SPIN while driving.
    Serial.println("WARN_MOTION_ACTIVE_COMMAND_IGNORED");
    return;
  }
  // ROS2 / Orange Pi owns path-length and turn-angle tasks. Do not start
  // autonomous ESP32 MOVE/SPIN goals; drive wheels only from NAV v,w.
  if (strncmp(cmd, "MOVE ", 5) == 0 || strncmp(cmd, "SPIN ", 5) == 0) {
    Serial.println("WARN_LOCAL_MOVE_SPIN_DISABLED_USE_NAV2");
    return;
  }

  // These old cascade settings have no effect in the tested FF+PID controller.
  if (strncmp(cmd,"MOTION LIMITS ",14)==0 ||
      strncmp(cmd,"MOTION HOLDPWM ",15)==0 ||
      strncmp(cmd,"MOTION ACCELKP ",15)==0 ||
      strncmp(cmd,"TUNE START ",11)==0 || strncmp(cmd,"CAP ",4)==0) {
    Serial.println("WARN_LEGACY_DRIVE_TUNING_DISABLED_USE_CODE_PROFILE");
    return;
  }
  // Only the explicit Orange Pi mission START may request this demo-session
  // reset. The operator has already declared that no pallet is physically on
  // the lift. Do not weaken the normal SESSION EMPTY / SAFE EMPTY commands.
  const bool demoStartEmpty = strcmp(cmd, "SESSION EMPTY DEMO START") == 0;
  if (strcmp(cmd, "SESSION EMPTY") == 0 || strcmp(cmd, "SAFE EMPTY") == 0 || demoStartEmpty) {
    const bool usualCargo = (cargoMode == CARGO_UNKNOWN || cargoMode == CARGO_EMPTY);
    const bool authorizedOldCarry = demoStartEmpty && cargoMode == CARGO_CARRY;
    if (motion.active || lift.active || !liftLimitTest.verified ||
        startupState == STARTUP_FAULT || (!usualCargo && !authorizedOldCarry) ||
        (liftTopSwitch() && liftBottomSwitch())) {
      Serial.println("ERR_SESSION_EMPTY_UNSAFE_OR_ALREADY_CARRYING");
      return;
    }
    if (authorizedOldCarry) {
      Serial.println("STARTUP_DEMO_SESSION_RESET previous=CARRY empty_confirmed_by_operator=1");
    }
    cargoMode = CARGO_EMPTY;
    if (liftPositionBottomVerified()) {
      startupState = STARTUP_READY;
      groundConfirmed = true;
      Serial.println("OK_SESSION_EMPTY_MIN_READY");
    } else {
      startupState = STARTUP_WAIT_COMMAND;
      groundConfirmed = false;
      Serial.println("OK_SESSION_EMPTY_NEED_LIFT_HOME_DOWN");
    }
    return;
  }
  if (strcmp(cmd, "LIFT HOME DOWN") == 0) {
    if (startupState != STARTUP_WAIT_COMMAND || cargoMode != CARGO_EMPTY || motion.active || lift.active || !liftLimitTest.verified) {
      Serial.println("ERR_HOME_NEEDS_SESSION_EMPTY_AND_IDLE");
      return;
    }
    if (liftTopSwitch() && liftBottomSwitch()) {
      startupState = STARTUP_FAULT;
      cargoMode = CARGO_FAULT;
      Serial.println("ERR_HOME_BOTH_LIMITS_OPEN");
      return;
    }
    if (liftPositionBottomVerified()) {
      startupState = STARTUP_READY;
      groundConfirmed = true;
      Serial.println("OK_HOME_ALREADY_MIN_READY");
      return;
    }
    beginLift(false, true, LIFT_MAX_TIME_MS, true);
    return;
  }
  if (strcmp(cmd, "CARGO PICKED") == 0 || strcmp(cmd, "SAFE CARRY") == 0) {
    if (motion.active || lift.active || startupState != STARTUP_READY || cargoMode != CARGO_PICK_PENDING || !liftPositionTopVerified()) {
      Serial.println("ERR_CARGO_PICKED_REQUIRES_PICK_PENDING_AND_MAX");
      return;
    }
    cargoMode = CARGO_CARRY;
    groundConfirmed = false;
    Serial.println("OK_CARGO_CARRY_CONFIRMED_BY_ORANGEPI");
    return;
  }
  if (strcmp(cmd, "CARGO EMPTY") == 0 || strcmp(cmd, "SAFE SETDOWN") == 0) {
    if (motion.active || lift.active || startupState != STARTUP_READY || cargoMode != CARGO_DROP_PENDING || !liftPositionBottomVerified()) {
      Serial.println("ERR_CARGO_EMPTY_REQUIRES_DROP_PENDING_AND_MIN");
      return;
    }
    cargoMode = CARGO_EMPTY;
    groundConfirmed = true;
    Serial.println("OK_CARGO_EMPTY_CONFIRMED_BY_ORANGEPI");
    return;
  }
  if (strcmp(cmd, "LIFT LIMITS") == 0 || strcmp(cmd, "LIFT LIMITS STATUS") == 0) {
    printLiftLimits();
    return;
  }
  if (strcmp(cmd, "LIFT LIMITS RESET") == 0 || strcmp(cmd, "LIFT LIMITS VERIFY") == 0) {
    Serial.println("INFO_LIFT_APPROVAL_IN_CODE_NO_MANUAL_NVS_COMMISSION");
    printLiftLimits();
    return;
  }
  if (strcmp(cmd, "LIFT STATUS") == 0) {
    printLiftStatus();
    return;
  }
  if (strcmp(cmd, "ENC") == 0) {
    printEnc();
    return;
  }
  if (strcmp(cmd, "ODOM") == 0) {
    printOdom();
    return;
  }
  if (strcmp(cmd, "PROFILE") == 0) {
    profile();
    printCPR4();
    return;
  }
  if (strcmp(cmd, "CAL4") == 0) {
    printCPR4();
    return;
  }
  if (strcmp(cmd, "MARK READ") == 0) {
    markRead();
    return;
  }
  if (strcmp(cmd, "MARK CANCEL") == 0) {
    revMark.active = false;
    Serial.println("OK_MARK_CANCEL");
    return;
  }
  {
    char w = 0, d = 0, extra = 0;
    if (sscanf(cmd, "MARK %c %c %c", &w, &d, &extra) == 2) {
      if ((w != 'L' && w != 'R') || (d != 'F' && d != 'B')) {
        Serial.println("ERR_MARK_USE_MARK_L_F_OR_MARK_R_B");
        return;
      }
      beginMark(w == 'L' ? 0 : 1, d == 'F' ? 1 : -1);
      return;
    }
  }
  if (strcmp(cmd, "HELP") == 0) {
    Serial.println("DRIVE: Orange Pi owns navigation tasks; ESP32 controls two wheels using NAV v,w with independent encoder FF+PID; lift remains an Orange Pi commanded actuator.");
    Serial.println("LOCAL: MOVE and SPIN absolute targets disabled; use Orange Pi Nav2 or task manager cmd_vel.");
    Serial.println("DIAG: ENC, ODOM, ZERO, ODOM ZERO, TRACK <measured_mm>, CPR L|R F|B <cpr>, MARK L|R F|B, MARK READ, MARK CANCEL");
    Serial.println("TUNING: PROFILE, MOTION STATUS; FF+PID gains and PWM limits from code.");
    Serial.println("IMU: IMU STATUS, IMU CAL, IMU ZERO, IMU AXIS OK, IMU HOLD ON, IMU SCALE <0.85..1.15>, IMU AXIS FORGET. HOLD OFF is disabled.");
    Serial.println("LIFT: SESSION EMPTY, LIFT HOME DOWN, LIFT UP MAX, CARGO PICKED, LIFT DOWN MAX, CARGO EMPTY, LIFT STATUS, LIFT STOP");
    Serial.println("NAV: Orange Pi owns all tasks, angles and paths; ESP32 follows MODE NAV ON + NAV <v_mps> <w_radps>; TASK STATUS is read-only compatibility.");
    Serial.println("SAFETY: SAFE OFF, STOP, STATUS; NAV deadman=400ms; hardware E-STOP required.");
    return;
  }
  if (lift.active) {
    Serial.println("ERR_LIFT_ACTIVE_USE_LIFT_STOP_OR_SAFE_OFF");
    return;
  }
  if (strcmp(cmd, "LIFT ARM") == 0) {
    if (motion.active || !pwmReady || !(cargoMode == CARGO_EMPTY || cargoMode == CARGO_CARRY) || !liftLimitTest.verified) {
      Serial.println("ERR_LIFT_UNSAFE_MODE_OR_DRIVE_BUSY");
      return;
    }
    lift.arm = true;
    lift.armMs = millis();
    armedShort = armedLong = false;
    Serial.println("OK_LIFT_ARM single_use_ttl_12s");
    return;
  }
  if (strcmp(cmd, "LIFT UP MAX") == 0 || strcmp(cmd, "LIFT DOWN MAX") == 0 || strcmp(cmd, "LIFT MAX UP") == 0 || strcmp(cmd, "LIFT MAX DOWN") == 0) {
    bool up = strstr(cmd, "UP") != nullptr;
    beginLift(up, true, LIFT_MAX_TIME_MS);
    return;
  }
  {
    char ld[8] = {};
    char extra = 0;
    unsigned long t = 0;
    if (sscanf(cmd, "LIFT TEST %7s %lu %c", ld, &t, &extra) == 2) {
      if ((strcmp(ld, "UP") != 0 && strcmp(ld, "DOWN") != 0) || t < 50 || t > LIFT_TEST_MAX_MS) {
        Serial.println("ERR_LIFT_TEST_USE_UP_OR_DOWN_50_TO_400_MS");
        return;
      }
      beginLift(strcmp(ld, "UP") == 0, false, (uint32_t)t);
      return;
    }
  }
  if (strncmp(cmd, "LIFT ", 5) == 0) {
    Serial.println("ERR_LIFT_USE_ARM_TEST_UP_MAX_DOWN_MAX_STATUS_STOP");
    return;
  }
  if (strcmp(cmd, "ZERO") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_BUSY");
      return;
    }
    revMark.active = false;
    resetEncoderCounters();
    resetOdom();
    Serial.println("OK_ZERO_ENCODERS_AND_ODOM");
    return;
  }
  if (strcmp(cmd, "ODOM ZERO") == 0) {
    if (motion.active || lift.active) {
      Serial.println("ERR_BUSY");
      return;
    }
    resetOdom();
    Serial.println("OK_ODOM_ZERO");
    return;
  }
  if (strcmp(cmd, "ARM") == 0 || strcmp(cmd, "ARM LONG") == 0) {
    if (motion.active || lift.active || !motionSafetyReady()) {
      Serial.println("ERR_BUSY_OR_CARGO_POSITION_NOT_AUTHORIZED");
      return;
    }
    lift.arm = false;
    armedShort = strcmp(cmd, "ARM") == 0;
    armedLong = !armedShort;
    armAt = millis();
    Serial.printf("OK_ARM type=%s valid_ms=15000 single_use=1\n", armedLong ? "LONG" : "SHORT");
    return;
  }
  if (motion.active || lift.active) {
    Serial.println("ERR_BUSY; only ENC/ODOM/MOTION STATUS/STATUS/STOP");
    return;
  }
  char letter = 0, extra = 0;
  float f1 = 0;
  if (sscanf(cmd, "TRACK %f %c", &f1, &extra) == 1) {
    if (!isfinite(f1) || f1 < 80 || f1 > 1500) {
      Serial.println("ERR_TRACK_80_TO_1500_MM");
      return;
    }
    trackMm = f1;
    saveDriveTuning();
    resetOdom();
    Serial.printf(DRIVE_TUNING_FROM_CODE ? "OK_TRACK %.2f MM_ODOM_RESET SESSION_ONLY\n" : "OK_TRACK %.2f MM_ODOM_RESET NVS\n", trackMm);
    return;
  }
  char calDir = 0;
  if (sscanf(cmd, "CPR %c %c %f %c", &letter, &calDir, &f1, &extra) == 3) {
    if ((letter != 'L' && letter != 'R') || (calDir != 'F' && calDir != 'B') || !isfinite(f1) || f1 < 100.0f || f1 > 20000.0f) {
      Serial.println("ERR_CPR_USE_L_OR_R_F_OR_B_100_TO_20000");
      return;
    }
    int wi = letter == 'L' ? 0 : 1, slot = calDir == 'F' ? 0 : 1;
    cpr4[wi][slot] = f1;
    cprVerified[wi][slot] = true;
    revMark.active = false;
    saveDriveTuning();
    resetOdom();
    armedShort = armedLong = false;
    Serial.println(DRIVE_TUNING_FROM_CODE ? "OK_CPR_UPDATED_SESSION_ONLY_ODOM_RESET" : "OK_CPR_UPDATED_NVS_ODOM_RESET");
    printCPR4();
    return;
  }
  Serial.println("ERR_UNKNOWN_COMMAND_OR_EXTRA_ARGS; send HELP");
}
static void imuIdleBiasTrack() {
  static bool initialized = false;
  static int32_t lastTicksL = 0, lastTicksR = 0;
  static uint32_t quietSince = 0, lastSample = 0;
  const uint32_t now = millis();
  if (!initialized) {
    initialized = true;
    lastTicksL = ticks[0];
    lastTicksR = ticks[1];
    quietSince = now;
    lastSample = imu.samples;
    return;
  }
  const bool tickChanged = (ticks[0] != lastTicksL || ticks[1] != lastTicksR);
  lastTicksL = ticks[0];
  lastTicksR = ticks[1];
  const bool busy = motion.active || lift.active || motionActive || !encoderReady || encoderReadFault || !imuHeadingHealthy() || fabsf(odom.vLmmps) > 1.0f || fabsf(odom.vRmmps) > 1.0f;
  if (tickChanged || busy) {
    quietSince = now;
    lastSample = imu.samples;
    return;
  }
  if (now - quietSince < 2000UL || lastSample == imu.samples) return;
  lastSample = imu.samples;
  if (now - imu.lastGoodMs > IMU_MOTION_MAX_AGE_MS) return;
  const float residual = imu.rawDps - imu.biasDps;
  if (!isfinite(residual) || fabsf(residual) > 0.35f) {
    quietSince = now;
    return;
  }
  imu.biasDps += 0.002f * residual;
}

char serialLine[96] = {};
size_t serialLen = 0;
bool serialOverflowDiscard = false;

void setup() {
  pinMode(L_EN, OUTPUT);
  pinMode(R_EN, OUTPUT);
  pinMode(LIFT_EN, OUTPUT);
  digitalWrite(L_EN, LOW);
  digitalWrite(R_EN, LOW);
  digitalWrite(LIFT_EN, LOW);

  // Mo rong bo dem UART RX/TX len 512 bytes de khong bi block CPU hay tran dem
  Serial.setRxBufferSize(512);
  Serial.setTxBufferSize(512);
  Serial.begin(115200);

  if (LIFT_EXTERNAL_LIMITS_INSTALLED) {
    pinMode(LIFT_TOP_PIN, INPUT_PULLUP);
    pinMode(LIFT_BOTTOM_PIN, INPUT_PULLUP);
  }
  for (int i = 0; i < 6; i++) attachPwm(i);
  offAll();
  pinMode(L_A, INPUT);
  pinMode(L_B, INPUT);
  pinMode(R_A, INPUT_PULLUP);
  pinMode(R_B, INPUT_PULLUP);
  encoderReady = setupHardwarePcnt();
  imuBegin();
  const uint32_t imuWakeMs = millis();
  if (!encoderReady) offAll();
  loadDriveTuning();
  lastStoppedAt = millis();
  resetOdom();
  restoreLiftStartup();

  const bool imuApproved = imuAxisStored();
  const bool priorPhysicalPass = IMPORT_EXISTING_IMU_CCW_PASS && !imuImportConsumed() && imu.detected && imu.addr == 0x68 && IMU_SDA == 16 && IMU_SCL == 17 && IMU_Z_SIGN == 1;
  if (imuApproved || priorPhysicalPass) {
    Serial.println("AUTO_IMU_WARMUP stationary_required");
    while (millis() - imuWakeMs < IMU_BOOT_WARMUP_MS) {
      offAll();
      delay(20);
    }
    bool imuCalOK = false;
    for (uint8_t attempt = 0; attempt < IMU_BOOT_CAL_MAX_TRIES; attempt++) {
      Serial.printf("AUTO_IMU_CAL attempt=%u\n", (unsigned)(attempt + 1));
      if (imuCalibrate()) {
        imuCalOK = true;
        break;
      }
      if (attempt + 1 < IMU_BOOT_CAL_MAX_TRIES) delay(2000);
    }
    if (imuCalOK) {
      imu.axisOK = true;
      if (!imuApproved) {
        if (imuRememberAxis() && imuMarkImportConsumed())
          Serial.println("OK_IMPORTED_PREVIOUS_IMU_CCW_PASS_TO_NVS");
        else {
          imu.axisOK = false;
          imuHoldEnabled = false;
          Serial.println("ERR_IMU_APPROVAL_NVS_SAVE_FAILED wheel_motion_locked");
        }
      }
      resetOdom();
      odom.lastImuYawDeg = imu.yawDeg;
      odom.fusedImuActive = false;
      imuHeadingFaultLatched = false;
      imuHoldEnabled = imu.axisOK;
      if (imu.axisOK) Serial.println("OK_AUTO_FUSED_ODOM_ON encoder_translation_plus_imu_yaw wheel_motion_requires_fresh_imu");
    } else {
      Serial.println("ERR_AUTO_IMU_CAL_FAILED wheel_motion_locked_manual_recovery_required");
    }
  } else {
    Serial.println("WARN_AUTO_IMU_AXIS_NOT_APPROVED wheel_motion_locked_verify_CCW_once_then_IMU_AXIS_OK");
  }

  Serial.println("ENCODER decoder=ESP32_HARDWARE_PCNT_A_RISE_FALL_B_DIRECTION CPR_NOMINAL_MODE=2xA");
  Serial.println("ODOM_AUTHORITY fused_encoder_translation_plus_IMU_yaw no_encoder_heading_fallback=1");
  Serial.println("INFO LIFT wiring approval=CODE; OrangePi alone commands lift and cargo; no NVS commissioning.");
  Serial.println("INFO NAV V11.1 independent FF+PID LF/LB/RF/RB; PWM_DOWN=30; NO_KICK; NO_HEADING_PID; ORIGINAL_RUNAWAY_GUARD_AND_STOP_ENABLED.");
  Serial.println("INFO LOCAL MOVE/SPIN disabled; Orange Pi owns all goals.");
  profile();
  printCPR4();
  imuStatus();

  // Xoa sach cac goi tin BRIDGE HEARTBEAT bi don u trong 16 giay cho IMU warmup
  while (Serial.available()) {
    Serial.read();
  }
  serialLen = 0;
  serialOverflowDiscard = false;
  imu.lastAttemptMs = 0;
  imu.lastSampleUs = micros();
  imuHeadingFaultLatched = false;
}

void loop() {
  updateLiftMotion();
  sampleLiftLimits();
  updateStartup();
  imuTick();
  if (!lift.active) disableLift();
  updateOdom();
  imuIdleBiasTrack();
  motionUpdate();

  static uint32_t idleTelemMs = 0;
  if (!motion.active && millis() - idleTelemMs >= BASE_TELEM_MS) {
    idleTelemMs = millis();
    motionTelem();
  }

  int budget = 128;
  while (Serial.available() && budget-- > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialOverflowDiscard) {
        serialOverflowDiscard = false;
        serialLen = 0;
      } else if (serialLen > 0) {
        serialLine[serialLen] = 0;
        command(serialLine);
        serialLen = 0;
      }
    } else if (c >= 32 && c <= 126) {
      if (!serialOverflowDiscard) {
        if (serialLen < sizeof(serialLine) - 1) {
          serialLine[serialLen++] = c;
        } else {
          // Neu dong lenh qua dai do nhieu, chi bo qua dong do, KHONG ngat dong co oan
          serialLen = 0;
          serialOverflowDiscard = true;
          Serial.println("WARN_SERIAL_LINE_OVERFLOW_IGNORED");
        }      }
    }
  }
}
