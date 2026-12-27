#include "hal/odrive_uart.h"

#include <driver/gpio.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr size_t kLineSize = 96;

uint8_t checksum(const char* text, size_t length) {
  uint8_t sum = 0;
  for (size_t i = 0; i < length; ++i) sum ^= static_cast<uint8_t>(text[i]);
  return sum;
}

// Check and strip the "*NN" at the end of a reply.
bool stripChecksum(char* line) {
  char* star = strrchr(line, '*');
  if (!star) return false;
  char* end = nullptr;
  const unsigned long expected = strtoul(star + 1, &end, 10);
  if (end == star + 1 || *end != '\0') return false;
  if (expected != checksum(line, star - line)) return false;
  *star = '\0';
  return true;
}

// Parse one finite float and move `text` past it.
bool parseFloat(const char*& text, float& value) {
  char* end = nullptr;
  const float v = strtof(text, &end);
  if (end == text || !isfinite(v)) return false;
  text = end;
  value = v;
  return true;
}

bool atEnd(const char* text) {
  while (*text == ' ') ++text;
  return *text == '\0';
}
}  // namespace

bool OdriveUart::begin(const OdriveUartConfig& cfg) {
  if (cfg.uartPort == 1) {
    serial_ = &Serial1;
  } else if (cfg.uartPort == 2) {
    serial_ = &Serial2;
  } else {
    return false;
  }
  replyTimeoutMs_ = cfg.replyTimeoutMs;
  serial_->begin(cfg.baud, SERIAL_8N1, cfg.rxPin, cfg.txPin);
  // Keep RX at idle level while the ODrive is off or unplugged.
  gpio_pullup_en(static_cast<gpio_num_t>(cfg.rxPin));
  return true;
}

void OdriveUart::send(const char* command) {
  char line[kLineSize + 8];
  const int n = snprintf(line, sizeof(line), "%s*%u\n", command,
                         static_cast<unsigned>(checksum(command, strlen(command))));
  if (n > 0 && static_cast<size_t>(n) < sizeof(line)) serial_->write(line, n);
}

bool OdriveUart::request(const char* command, char* reply, size_t size) {
  while (serial_->available()) serial_->read();  // drop leftovers of an earlier reply
  send(command);

  size_t length = 0;
  const uint32_t start = millis();
  while (millis() - start < replyTimeoutMs_) {
    while (serial_->available()) {
      const char c = static_cast<char>(serial_->read());
      if (c == '\r' || c == '\n') {
        if (length == 0) continue;  // second half of the previous CR/LF
        reply[length] = '\0';
        return stripChecksum(reply);
      }
      if (length + 1 >= size) return false;
      reply[length++] = c;
    }
    vTaskDelay(1);
  }
  return false;
}

void OdriveUart::setVelocity(float turnsPerSec) {
  char command[kLineSize];
  snprintf(command, sizeof(command), "v 0 %.4f 0", turnsPerSec);
  send(command);
}

void OdriveUart::feedWatchdog() { send("u 0"); }

void OdriveUart::clearErrors() { send("sc"); }

void OdriveUart::write(const char* property, float value) {
  char command[kLineSize];
  snprintf(command, sizeof(command), "w %s %.4f", property, value);
  send(command);
}

void OdriveUart::write(const char* property, uint32_t value) {
  char command[kLineSize];
  snprintf(command, sizeof(command), "w %s %lu", property, static_cast<unsigned long>(value));
  send(command);
}

bool OdriveUart::read(const char* property, float& value) {
  char command[kLineSize], reply[kLineSize];
  snprintf(command, sizeof(command), "r %s", property);
  if (!request(command, reply, sizeof(reply))) return false;
  const char* p = reply;
  float v;
  if (!parseFloat(p, v) || !atEnd(p)) return false;
  value = v;
  return true;
}

bool OdriveUart::read(const char* property, uint32_t& value) {
  char command[kLineSize], reply[kLineSize];
  snprintf(command, sizeof(command), "r %s", property);
  if (!request(command, reply, sizeof(reply))) return false;
  // booleans may be reported as words
  if (strcasecmp(reply, "true") == 0) { value = 1; return true; }
  if (strcasecmp(reply, "false") == 0) { value = 0; return true; }
  char* end = nullptr;
  errno = 0;
  const unsigned long v = strtoul(reply, &end, 10);
  if (end == reply || errno != 0 || !atEnd(end)) return false;
  value = static_cast<uint32_t>(v);
  return true;
}

bool OdriveUart::readFeedback(float& posTurns, float& velTurnsPerSec) {
  char reply[kLineSize];
  if (!request("f 0", reply, sizeof(reply))) return false;
  const char* p = reply;
  float pos, vel;
  if (!parseFloat(p, pos) || !parseFloat(p, vel) || !atEnd(p)) return false;
  posTurns = pos;
  velTurnsPerSec = vel;
  return true;
}
