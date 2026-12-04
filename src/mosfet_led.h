#pragma once

#include <Arduino.h>

constexpr uint32_t LED_BLINK_INTERVAL_MS = 3000;
constexpr uint32_t LED_PULSE_MS = 100;

class MosfetLed {
 public:
  explicit MosfetLed(uint8_t gate) : gate_(gate) {}

  void begin() {
    digitalWrite(gate_, LOW);
    pinMode(gate_, OUTPUT);
  }

  bool pulsing() const { return on_; }

  void tick(uint32_t now, bool streaming) {
    if (!streaming) {
      if (on_) digitalWrite(gate_, LOW);
      on_ = false;
      streaming_ = false;
      return;
    }
    if (!streaming_) {
      streaming_ = true;
      cycleMs_ = now;  // First pulse 3 s after the radio becomes available.
    }
    const uint32_t elapsed = now - cycleMs_;
    if (elapsed >= LED_BLINK_INTERVAL_MS) {
      cycleMs_ += (elapsed / LED_BLINK_INTERVAL_MS) * LED_BLINK_INTERVAL_MS;
      pulseMs_ = now;
      on_ = true;
      digitalWrite(gate_, HIGH);
    } else if (on_ && now - pulseMs_ >= LED_PULSE_MS) {
      on_ = false;
      digitalWrite(gate_, LOW);
    }
  }

 private:
  const uint8_t gate_;
  uint32_t cycleMs_ = 0, pulseMs_ = 0;
  bool on_ = false, streaming_ = false;
};
