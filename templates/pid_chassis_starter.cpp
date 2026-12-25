// Portable non-blocking PID + omni/line-follower loop stub (ESP32 / STM32).
// Rules: zero blocking delay() / HAL_Delay(); deterministic dt + filtered D term.
#include <stdint.h>

#if defined(ARDUINO)
  #include <Arduino.h>
  static inline uint32_t nowUs() { return micros(); }
#elif defined(USE_HAL_DRIVER)
  extern "C" uint32_t HAL_GetTick(void);
  static inline uint32_t nowUs() { return HAL_GetTick() * 1000U; }
#else
  extern uint32_t platform_micros(void);
  static inline uint32_t nowUs() { return platform_micros(); }
#endif

struct PidConfig {
  float kp = 1.20f;
  float ki = 0.00f;
  float kd = 0.12f;
  float dAlpha = 0.25f;      // Low-pass coefficient on derivative term
  float outLimit = 1.00f;    // Normalized command [-1, +1]
  float iLimit = 0.40f;      // Anti-windup integrator clamp
};

struct PidState {
  float integral = 0.0f;
  float prevError = 0.0f;
  float dFiltered = 0.0f;
};

static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float pidUpdate(const PidConfig& c, PidState& s, float error, float dt) {
  if (dt <= 0.0f || dt > 0.05f) return 0.0f;
  s.integral = clampf(s.integral + error * dt, -c.iLimit, c.iLimit);
  float dRaw = (error - s.prevError) / dt;
  s.dFiltered = c.dAlpha * dRaw + (1.0f - c.dAlpha) * s.dFiltered;
  s.prevError = error;
  return clampf(c.kp * error + c.ki * s.integral + c.kd * s.dFiltered, -c.outLimit, c.outLimit);
}

struct WheelCmd4 { float fl, fr, rl, rr; };

static inline WheelCmd4 mixOmni(float vx, float vy, float wz) {
  float fl = vx - vy - wz, fr = vx + vy + wz;
  float rl = vx + vy - wz, rr = vx - vy + wz;
  float maxMag = 1.0f;
  const float vals[4] = {fl, fr, rl, rr};
  for (int i = 0; i < 4; ++i) {
    float a = (vals[i] < 0.0f) ? -vals[i] : vals[i];
    if (a > maxMag) maxMag = a;
  }
  return {fl / maxMag, fr / maxMag, rl / maxMag, rr / maxMag};
}

// Implement platform-specific sensor/motor hooks in your board driver file.
extern float readLineErrorNormalized(void); // [-1.0 left .. +1.0 right]
extern void writeMotorNormalized(const WheelCmd4& cmd);

class ChassisController {
public:
  explicit ChassisController(uint32_t periodUs = 2000U) : periodUs_(periodUs) {}

  void reset() { state_ = PidState{}; lastUs_ = nowUs(); }

  void tick(float baseSpeed, float strafeVy = 0.0f) {
    uint32_t t = nowUs();
    if ((uint32_t)(t - lastUs_) < periodUs_) return;
    float dt = (float)(uint32_t)(t - lastUs_) * 1e-6f;
    lastUs_ = t;

    float err = readLineErrorNormalized();
    float wz = pidUpdate(cfg_, state_, err, dt);
    WheelCmd4 cmd = mixOmni(baseSpeed, strafeVy, wz);
    writeMotorNormalized(cmd);
  }

  PidConfig& config() { return cfg_; }

private:
  uint32_t periodUs_;
  uint32_t lastUs_ = 0;
  PidConfig cfg_{};
  PidState state_{};
};

// Example non-blocking super-loop usage:
//   ChassisController bot(2000); // 500 Hz
//   void setup() { bot.reset(); }
//   void loop()  { bot.tick(0.55f, 0.0f); }
