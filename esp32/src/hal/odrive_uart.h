#pragma once
// ODrive (S1 / Pro / Micro) over UART, using the ODrive ASCII protocol.
//
// Every line carries a checksum. The ODrive then ignores corrupted commands and
// adds a checksum to its replies, so a noisy cable can't turn into a wrong speed.
//
// Not thread-safe: use it from one task only.

#include <Arduino.h>

struct OdriveUartConfig {
  int uartPort;             // 1 or 2 (0 is taken by micro-ROS)
  int rxPin;                // ESP32 RX <- ODrive UART TX (G06)
  int txPin;                // ESP32 TX -> ODrive UART RX (G07)
  uint32_t baud;            // must match odrv0.config.uart_a_baudrate
  uint32_t replyTimeoutMs;  // how long to wait for an answer
};

class OdriveUart {
 public:
  bool begin(const OdriveUartConfig& cfg);

  // Fire-and-forget commands (the ODrive does not acknowledge these).
  void setVelocity(float turnsPerSec);  // also selects velocity control, feeds the watchdog
  void feedWatchdog();
  void clearErrors();
  void write(const char* property, float value);
  void write(const char* property, uint32_t value);

  // Return false on timeout, bad checksum or a reply that isn't a number.
  bool read(const char* property, float& value);
  bool read(const char* property, uint32_t& value);
  bool readFeedback(float& posTurns, float& velTurnsPerSec);

 private:
  void send(const char* command);
  bool request(const char* command, char* reply, size_t size);

  HardwareSerial* serial_ = nullptr;
  uint32_t replyTimeoutMs_ = 20;
};
