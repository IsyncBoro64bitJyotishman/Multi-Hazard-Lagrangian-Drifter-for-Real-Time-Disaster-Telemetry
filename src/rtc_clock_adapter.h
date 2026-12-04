#pragma once

#include <Arduino.h>
#include <EEPROM.h>
#include <RTClib.h>
#include "field_sensors.h"

namespace buoy11 {
struct SampleTime {
  uint32_t utcUnix;  // 0 while using uptime fallback
  uint32_t uptimeS;
};

class RtcClock {
 public:
  uint32_t bootId = 0;
  bool bootOk = false;

  void begin() {
    // EEPROM bytes 0-191 reserved. Rotate 32 slots, commit marker written last.
    uint8_t next = 0;
    for (uint8_t slot = 0; slot < 32; ++slot) {
      const int offset = slot * SLOT_BYTES;
      if (EEPROM.read(offset + 5) != MARKER) continue;
      uint32_t stored;
      EEPROM.get(offset, stored);
      if (stored && stored <= MAX_BOOT && EEPROM.read(offset + 4) == checksum(stored) &&
          stored > bootId) {
        bootId = stored;
        next = (slot + 1) % 32;
      }
    }
    // Keep the existing ID monotonic for the life of the reserved EEPROM.
    if (bootId >= MAX_BOOT) return;
    ++bootId;
    const int offset = next * SLOT_BYTES;
    EEPROM.update(offset + 5, 0);
    EEPROM.put(offset, bootId);
    EEPROM.update(offset + 4, checksum(bootId));
    EEPROM.update(offset + 5, MARKER);
    uint32_t saved;
    EEPROM.get(offset, saved);
    bootOk = saved == bootId && EEPROM.read(offset + 4) == checksum(bootId)
                             && EEPROM.read(offset + 5) == MARKER;
  }

  SampleTime stamp(uint32_t now) {
    // Accumulate whole seconds with a rolling millisecond anchor (millis wrap safe).
    const uint32_t seconds = (now - uptimeAnchorMs_) / 1000;
    uptimeAnchorMs_ += seconds * 1000;
    uptimeS_ += seconds;

    uint8_t status, raw[7];
    if (!readRegs(0x68, 0x0F, &status, 1) || (status & 0xF0) ||
        !readRegs(0x68, 0, raw, sizeof(raw))) return {0, uptimeS_};
    // UTC, 24h mode, years 2000-2099. Reject invalid BCD and oscillator flags.
    if ((raw[0] & 0x80) || (raw[2] & 0xC0) || (raw[5] & 0xE0) || raw[3] < 1 || raw[3] > 7 ||
        !validBcd(raw[0]) || !validBcd(raw[1]) || !validBcd(raw[2]) ||
        !validBcd(raw[4]) || !validBcd(raw[5]) || !validBcd(raw[6])) return {0, uptimeS_};
    const DateTime time(2000 + bcd(raw[6]), bcd(raw[5]), bcd(raw[4]),
                        bcd(raw[2]), bcd(raw[1]), bcd(raw[0]));
    return {time.isValid() ? time.unixtime() : 0, uptimeS_};
  }

 private:
  static constexpr uint8_t SLOT_BYTES = 6, MARKER = 0xA5;
  static constexpr uint32_t MAX_BOOT = 0x0FFFFFFFUL;
  uint32_t uptimeAnchorMs_ = 0, uptimeS_ = 0;
  static bool validBcd(uint8_t n) { return (n >> 4) <= 9 && (n & 15) <= 9; }
  static uint8_t bcd(uint8_t n) { return (n >> 4) * 10 + (n & 15); }
  static uint8_t checksum(uint32_t n) {
    const uint8_t bytes[] = {uint8_t(n), uint8_t(n >> 8), uint8_t(n >> 16), uint8_t(n >> 24)};
    return OneWire::crc8(bytes, sizeof(bytes));
  }
};
} // namespace buoy11
