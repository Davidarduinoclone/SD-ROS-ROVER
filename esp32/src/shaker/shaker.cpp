#include "shaker/shaker.h"

#include <math.h>

namespace {
// ODrive enum values (ODriveEnums.h in the ODriveArduino library)
constexpr uint32_t kAxisIdle = 1;
constexpr uint32_t kAxisClosedLoop = 8;
constexpr uint32_t kControlModeVelocity = 2;
constexpr uint32_t kInputModeVelRamp = 2;

constexpr float kMinFrequency = 0.02f;     // Hz, smaller commands mean "stop"
constexpr float kStoppedFrequency = 0.1f;  // Hz, slow enough to switch the motor off
constexpr uint8_t kMaxMissedPolls = 3;
constexpr uint32_t kSlowPollMs = 500;      // voltage and error flags

class Lock {
 public:
  explicit Lock(SemaphoreHandle_t m) : m_(m) { xSemaphoreTake(m_, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(m_); }
 private:
  SemaphoreHandle_t m_;
};

bool nearly(float a, float b) { return fabsf(a - b) <= 0.001f + 0.001f * fabsf(b); }
}  // namespace

bool Shaker::begin(const ShakerConfig& cfg) {
  if (cfg.motorTurnsPerCycle == 0 || cfg.maxFrequency <= 0 || cfg.maxAcceleration <= 0) return false;
  // the watchdog must survive a few late or lost messages
  if (cfg.periodMs == 0 || cfg.watchdogTimeoutS * 1000.0f < 4.0f * cfg.periodMs) return false;

  cfg_ = cfg;
  mutex_ = xSemaphoreCreateMutex();
  if (!mutex_) return false;
  if (!odrive_.begin(cfg_.uart)) return false;

  return xTaskCreatePinnedToCore(&Shaker::taskEntry, "shaker", 4096, this, cfg_.taskPriority,
                                 nullptr, cfg_.taskCore) == pdPASS;
}

void Shaker::setFrequency(float hz) {
  if (!isfinite(hz) || fabsf(hz) < kMinFrequency) hz = 0.0f;
  hz = fmaxf(-cfg_.maxFrequency, fminf(cfg_.maxFrequency, hz));

  Lock lock(mutex_);
  cmdHz_ = hz;
  lastCmdMs_ = millis();
  haveCmd_ = true;
  if (hz == 0.0f) resetFault_ = true;
}

ShakerStatus Shaker::status() const {
  Lock lock(mutex_);
  return status_;
}

void Shaker::taskEntry(void* arg) { static_cast<Shaker*>(arg)->run(); }

void Shaker::run() {
  for (;;) {
    step();
    // plain delay: after a slow exchange, don't try to catch up
    vTaskDelay(pdMS_TO_TICKS(cfg_.periodMs));
  }
}

void Shaker::step() {
  bool reset;
  {
    Lock lock(mutex_);
    const bool fresh = haveCmd_ && (millis() - lastCmdMs_) <= cfg_.cmdTimeoutMs;
    now_.target = fresh ? cmdHz_ : 0.0f;
    reset = resetFault_;
    resetFault_ = false;
  }
  const bool wantRun = now_.target != 0.0f;

  switch (now_.state) {
    case ShakerState::Offline:
      if (pollOdrive()) {
        // The ESP32 may have restarted while the motor was turning.
        if (axisState_ == kAxisClosedLoop) requestIdle();
        enter(ShakerState::Idle);
      }
      break;

    case ShakerState::Idle:
      odrive_.feedWatchdog();
      if (!pollOdrive()) {
        if (missedPolls_ >= kMaxMissedPolls) enter(ShakerState::Offline);
      } else if (wantRun) {
        // Done on every start, because the ODrive may have rebooted in between.
        if (!configureOdrive()) {
          raiseFault(ShakerFault::ConfigRejected);
          break;
        }
        odrive_.write("axis0.requested_state", kAxisClosedLoop);
        enter(ShakerState::Arming);
      }
      break;

    case ShakerState::Arming:
      odrive_.setVelocity(0.0f);
      if (!wantRun) {
        requestIdle();
        enter(ShakerState::Idle);
      } else if (pollOdrive() && axisState_ == kAxisClosedLoop) {
        enter(ShakerState::Running);
      } else if (millis() - stateSinceMs_ >= cfg_.armTimeoutMs) {
        raiseFault(missedPolls_ ? ShakerFault::CommLost : ShakerFault::ArmFailed);
      }
      break;

    case ShakerState::Running:
    case ShakerState::Stopping:
      // "v" also feeds the ODrive's watchdog
      odrive_.setVelocity(now_.target * cfg_.motorTurnsPerCycle);
      if (!pollOdrive()) {
        if (missedPolls_ >= kMaxMissedPolls) raiseFault(ShakerFault::CommLost);
      } else if (axisState_ != kAxisClosedLoop) {
        raiseFault(ShakerFault::Disarmed);
      } else if (now_.state == ShakerState::Running) {
        if (!wantRun) {
          stopAllowanceMs_ = cfg_.stopTimeoutMs + static_cast<uint32_t>(
              1000.0f * fabsf(now_.measured) / cfg_.maxAcceleration);
          enter(ShakerState::Stopping);
        }
      } else if (wantRun) {
        enter(ShakerState::Running);
      } else if (fabsf(now_.measured) < kStoppedFrequency ||
                 millis() - stateSinceMs_ >= stopAllowanceMs_) {
        requestIdle();
        enter(ShakerState::Idle);
      }
      break;

    case ShakerState::Fault:
      // Repeated on purpose: it still works if only the ODrive -> ESP32 wire broke.
      // The watchdog is deliberately not fed here.
      requestIdle();
      pollOdrive();
      if (reset) {
        now_.fault = ShakerFault::None;
        now_.odriveError = 0;
        odrive_.clearErrors();
        enter(ShakerState::Offline);
      }
      break;
  }

  Lock lock(mutex_);
  status_ = now_;
}

void Shaker::enter(ShakerState state) {
  now_.state = state;
  stateSinceMs_ = millis();
  if (state == ShakerState::Offline) {
    now_.measured = 0.0f;
    now_.busVoltage = 0.0f;
  }
}

void Shaker::raiseFault(ShakerFault fault) {
  requestIdle();
  readErrors();
  now_.fault = fault;
  enter(ShakerState::Fault);
}

void Shaker::requestIdle() {
  odrive_.setVelocity(0.0f);
  odrive_.write("axis0.requested_state", kAxisIdle);
}

// These settings live in the ODrive's RAM only; nothing is saved to its flash.
bool Shaker::configureOdrive() {
  const float ramp = cfg_.maxAcceleration * fabsf(cfg_.motorTurnsPerCycle);

  odrive_.setVelocity(0.0f);
  odrive_.write("axis0.controller.config.control_mode", kControlModeVelocity);
  odrive_.write("axis0.controller.config.input_mode", kInputModeVelRamp);
  odrive_.write("axis0.controller.config.vel_ramp_rate", ramp);
  odrive_.write("axis0.config.watchdog_timeout", cfg_.watchdogTimeoutS);
  odrive_.feedWatchdog();  // the new timeout applies from the next feed
  odrive_.write("axis0.config.enable_watchdog", static_cast<uint32_t>(1));
  odrive_.clearErrors();

  // Writes are not acknowledged, so read back everything safety depends on.
  uint32_t controlMode, inputMode, watchdogOn;
  float rampRead, watchdogRead;
  const bool ok =
      odrive_.read("axis0.controller.config.control_mode", controlMode) &&
      odrive_.read("axis0.controller.config.input_mode", inputMode) &&
      odrive_.read("axis0.controller.config.vel_ramp_rate", rampRead) &&
      odrive_.read("axis0.config.watchdog_timeout", watchdogRead) &&
      odrive_.read("axis0.config.enable_watchdog", watchdogOn) &&
      controlMode == kControlModeVelocity && inputMode == kInputModeVelRamp &&
      nearly(rampRead, ramp) && nearly(watchdogRead, cfg_.watchdogTimeoutS) && watchdogOn == 1;
  odrive_.feedWatchdog();
  return ok;
}

bool Shaker::pollOdrive() {
  float pos, vel;
  if (!odrive_.read("axis0.current_state", axisState_) || !odrive_.readFeedback(pos, vel)) {
    if (missedPolls_ < 255) ++missedPolls_;
    return false;
  }
  missedPolls_ = 0;
  now_.measured = vel / cfg_.motorTurnsPerCycle;

  if (millis() - lastSlowPollMs_ >= kSlowPollMs) {
    lastSlowPollMs_ = millis();
    odrive_.read("vbus_voltage", now_.busVoltage);
    // During a fault keep the errors captured when it happened.
    if (now_.state != ShakerState::Fault) readErrors();
  }
  return true;
}

void Shaker::readErrors() {
  uint32_t active = 0, reason = 0;
  const bool gotActive = odrive_.read("axis0.active_errors", active);
  const bool gotReason = odrive_.read("axis0.disarm_reason", reason);
  if (gotActive || gotReason) now_.odriveError = active | reason;
}
