#pragma once
// Bridge shaker: an eccentric mass on a BLDC motor driven by an ODrive S1 (UART).
// One turn of the mass = one vibration cycle, so frequency (Hz) = mass speed (turns/s).
//
// The ODrive runs the motor's own speed loop. This class decides when it may run:
//
//   Offline -> Idle -> Arming -> Running -> Stopping -> Idle
//                 \________ any problem ________/ -> Fault -> (command 0) -> Offline
//
//   * Commands must keep arriving (cmdTimeoutMs), otherwise the shaker ramps to 0.
//   * A fault latches: the shaker only runs again after an explicit 0 command.
//   * The ODrive's own watchdog disarms the motor if the ESP32 or the cable dies.
//
// Public methods are thread-safe (the micro-ROS task calls them).

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "hal/odrive_uart.h"

struct ShakerConfig {
  OdriveUartConfig uart;
  float motorTurnsPerCycle;  // motor turns per turn of the mass: 1 = direct drive, negative = reversed
  float maxFrequency;        // Hz, commands are clamped to +/- this
  float maxAcceleration;     // Hz/s, ramp used by the ODrive
  uint32_t cmdTimeoutMs;     // ramp to 0 if no command for this long
  uint32_t armTimeoutMs;     // max time to enter closed loop control
  uint32_t stopTimeoutMs;    // extra time allowed after the ramp before letting the motor coast
  float watchdogTimeoutS;    // ODrive disarms if it hears nothing for this long
  uint32_t periodMs;         // task period
  UBaseType_t taskPriority;
  BaseType_t taskCore;
};

enum class ShakerState : uint8_t {
  Offline = 0,   // no answer from the ODrive
  Idle = 1,      // connected, motor off
  Arming = 2,    // waiting for closed loop control
  Running = 3,
  Stopping = 4,  // ramping to 0 before switching the motor off
  Fault = 5,     // latched until a 0 command arrives
};

enum class ShakerFault : uint8_t {
  None = 0,
  CommLost = 1,        // ODrive stopped answering while active
  ConfigRejected = 2,  // ODrive did not accept the settings
  ArmFailed = 3,       // closed loop control refused (not calibrated? see odriveError)
  Disarmed = 4,        // ODrive switched the motor off by itself (see odriveError)
};

struct ShakerStatus {
  ShakerState state = ShakerState::Offline;
  ShakerFault fault = ShakerFault::None;
  float target = 0.0f;       // Hz, after clamping and timeout
  float measured = 0.0f;     // Hz, from the ODrive's encoder
  float busVoltage = 0.0f;   // V
  uint32_t odriveError = 0;  // ODrive.Error bits: active_errors | disarm_reason
};

class Shaker {
 public:
  // Starts the task. A missing ODrive is not an error: the task keeps looking for it.
  bool begin(const ShakerConfig& cfg);

  // Vibration frequency in Hz; sign = direction, 0 = stop and clear a fault.
  void setFrequency(float hz);

  ShakerStatus status() const;

 private:
  static void taskEntry(void* arg);
  void run();
  void step();

  void enter(ShakerState state);
  void raiseFault(ShakerFault fault);
  void requestIdle();
  bool configureOdrive();
  bool pollOdrive();  // read state, speed, voltage, errors
  void readErrors();

  ShakerConfig cfg_{};
  OdriveUart odrive_;

  // used by the task only
  ShakerStatus now_{};
  uint32_t axisState_ = 0;
  uint32_t stateSinceMs_ = 0;
  uint32_t lastSlowPollMs_ = 0;
  uint32_t stopAllowanceMs_ = 0;
  uint8_t missedPolls_ = 0;

  // shared with other tasks, protected by mutex_
  mutable SemaphoreHandle_t mutex_ = nullptr;
  float cmdHz_ = 0.0f;
  uint32_t lastCmdMs_ = 0;
  bool haveCmd_ = false;
  bool resetFault_ = false;
  ShakerStatus status_{};
};
