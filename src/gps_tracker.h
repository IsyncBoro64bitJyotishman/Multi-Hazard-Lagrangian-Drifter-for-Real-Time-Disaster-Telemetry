#pragma once

#include <Arduino.h>
#include <TinyGPS++.h>
#include <math.h>

struct DriftFix {
  bool hasFix;
  int32_t latE6;
  int32_t lonE6;
  float speedMps;
  float speedKmph;
  int16_t satellites;  // -1 = missing or stale
};

class GpsTracker {
 public:
  explicit GpsTracker(HardwareSerial &port)
      : port_(port), gpRmc_(parser_, "GPRMC", 2), gnRmc_(parser_, "GNRMC", 2),
        gpGga_(parser_, "GPGGA", 6), gnGga_(parser_, "GNGGA", 6) {}

  void begin(uint32_t baud) { port_.begin(baud); }

  void tick() {
    // Bound work per call, even with a continuously busy UART.
    for (uint8_t left = 96; left && port_.available(); --left) {
      if (!parser_.encode(static_cast<char>(port_.read()))) continue;
      const bool positionUpdated = parser_.location.isUpdated();
      if (positionUpdated) {
        latE6_ = toE6(parser_.location.rawLat());
        lonE6_ = toE6(parser_.location.rawLng());
      }

      // A checksum-valid no-fix sentence invalidates the previous fix and speed.
      if (noFix(gpRmc_, true) || noFix(gnRmc_, true) ||
          noFix(gpGga_, false) || noFix(gnGga_, false)) {
        fix_ = false;
        speedSeen_ = false;
      } else if (positionUpdated) {
        fix_ = labs(latE6_) <= 90000000L && labs(lonE6_) <= 180000000L;
        fixMs_ = millis();
      }
      if (parser_.speed.isUpdated()) {
        const float speed = parser_.speed.mps();
        if (fix_ && isfinite(speed) && speed >= 0 && speed <= 100) {
          speedMps_ = speed;
          speedKmph_ = speed * 3.6f;
          speedSeen_ = true;
          speedMs_ = millis();
        } else {
          speedSeen_ = false;
        }
      }
      if (parser_.satellites.isUpdated()) {
        const uint32_t satellites = parser_.satellites.value();
        satellites_ = satellites <= 99 ? static_cast<int16_t>(satellites) : -1;
        satMs_ = millis();
      }
    }
    const uint32_t now = millis();
    if (now - fixMs_ > MAX_AGE_MS) fix_ = false;
    if (now - speedMs_ > MAX_AGE_MS) speedSeen_ = false;
    if (now - satMs_ > MAX_AGE_MS) satellites_ = -1;
  }

  DriftFix snapshot() const {
    return {fix_, latE6_, lonE6_, fix_ && speedSeen_ ? speedMps_ : NAN,
            fix_ && speedSeen_ ? speedKmph_ : NAN, satellites_};
  }

 private:
  static constexpr uint32_t MAX_AGE_MS = 3000;
  HardwareSerial &port_;
  TinyGPSPlus parser_;
  TinyGPSCustom gpRmc_, gnRmc_, gpGga_, gnGga_;
  int32_t latE6_ = 0, lonE6_ = 0;
  float speedMps_ = NAN, speedKmph_ = NAN;
  uint32_t fixMs_ = 0, speedMs_ = 0, satMs_ = 0;
  int16_t satellites_ = -1;
  bool fix_ = false, speedSeen_ = false;

  static int32_t toE6(const RawDegrees &raw) {
    // TinyGPS++ stores integer billionths. Avoid AVR's float coordinate rounding.
    const int32_t scaled = raw.deg * 1000000L + (raw.billionths + 500UL) / 1000UL;
    return raw.negative ? -scaled : scaled;
  }

  static bool noFix(TinyGPSCustom &field, bool rmc) {
    if (!field.isUpdated()) return false;
    const char status = field.value()[0];
    return rmc ? status != 'A' : status < '1' || status > '5';
  }
};
