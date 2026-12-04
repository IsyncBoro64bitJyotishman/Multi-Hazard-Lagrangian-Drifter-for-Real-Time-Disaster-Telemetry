#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <BME280.h>
#include <OneWire.h>
#include <math.h>
#include "hazard_engine.h"

namespace buoy11 {
inline bool readRegs(uint8_t address, uint8_t start, uint8_t *bytes, uint8_t size) {
  Wire.beginTransmission(address);
  Wire.write(start);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size) != size) return false;
  for (uint8_t i = 0; i < size; ++i) bytes[i] = Wire.read();
  return true;
}

inline bool writeReg(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

class WaterProbe {
 public:
  explicit WaterProbe(uint8_t pin) : bus_(pin) {}

  void tick(uint32_t now, uint32_t period, uint32_t retry,
            bool &valid, float &temperature, uint32_t &lastStartMs) {
    if (!found_) {
      if (attempted_ && now - lastProbeMs_ < retry) return;
      attempted_ = true;
      lastProbeMs_ = now;
      bus_.reset_search();
      found_ = bus_.search(rom_) && rom_[0] == 0x28 && OneWire::crc8(rom_, 7) == rom_[7];
      if (!found_) { valid = false; return; }
      lastStartMs = now - period;
    }

    if (converting_) {
      const uint32_t elapsed = now - lastStartMs;
      if (elapsed < 750) return;  // 12-bit worst case, external VDD
      if (!bus_.read_bit()) {
        if (elapsed >= 850) lost(now, valid);
        return;
      }
      converting_ = false;
      if (!bus_.reset()) { lost(now, valid); return; }
      bus_.select(rom_);
      bus_.write(0xBE); // read scratchpad
      uint8_t bytes[9];
      for (uint8_t &value : bytes) value = bus_.read();
      if (OneWire::crc8(bytes, 8) != bytes[8] ||
          (bytes[4] & 0x9F) != 0x1F) { lost(now, valid); return; }
      uint16_t raw = (static_cast<uint16_t>(bytes[1]) << 8) | bytes[0];
      const uint8_t undefinedBits = 3 - ((bytes[4] >> 5) & 3);
      raw &= static_cast<uint16_t>(~((1u << undefinedBits) - 1u));
      const float value = static_cast<int16_t>(raw) * 0.0625f;
      valid = within(value, -10, 85);  // Original v1 bounds.
      if (valid) temperature = value;
    }

    if (now - lastStartMs >= period) {
      if (!bus_.reset()) { lost(now, valid); return; }
      bus_.select(rom_);
      bus_.write(0x44);  // start conversion and return to loop
      lastStartMs = millis();
      converting_ = true;
    }
  }

 private:
  OneWire bus_;
  uint8_t rom_[8];
  bool found_ = false, converting_ = false, attempted_ = false;
  uint32_t lastProbeMs_ = 0;

  void lost(uint32_t now, bool &valid) {
    found_ = converting_ = valid = false;
    lastProbeMs_ = now;
  }
};

// Use the BME280 library's compensation with checked Wire transactions.
class WeatherSensor : private BME280 {
 public:
  WeatherSensor() : BME280(Settings(OSR_X1, OSR_X1, OSR_X1, Mode_Normal,
                                    StandbyTime_125ms, Filter_Off)) {}
  float pressure = NAN, humidity = NAN, temperature = NAN;

  void tick(uint32_t now) {
    if (now - lastPollMs_ < (online_ ? 1000UL : 10000UL) && attempted_) return;
    lastPollMs_ = now;
    attempted_ = true;
    failed_ = false;
    if (!online_) {
      for (uint8_t address = 0x76; address <= 0x77; ++address) {
        uint8_t id, status;
        if (!readRegs(address, 0xD0, &id, 1) || id != 0x60 ||
            !readRegs(address, 0xF3, &status, 1) || (status & 1)) continue;
        address_ = address;
        failed_ = false;
        if (writeReg(address_, 0xF4, 0) && writeReg(address_, 0xF5, 0x40) && BME280::begin() && !failed_) { online_ = true; break; }
      }
      return;  // Allow the first normal-mode conversion to complete.
    }

    BME280::read(pressure, temperature, humidity);
    if (failed_ || !within(pressure, 300, 1100) || !within(humidity, 0, 100) ||
        !within(temperature, -40, 85)) {
      online_ = false;
      pressure = temperature = humidity = NAN;
    }
  }

 private:
  uint8_t address_ = 0;
  bool online_ = false, failed_ = false, attempted_ = false;
  uint32_t lastPollMs_ = 0;

  bool ReadRegister(uint8_t reg, uint8_t *data, uint8_t length) override {
    memset(data, 0, length);
    const bool ok = readRegs(address_, reg, data, length);
    const bool invalidSample = ok && reg == 0xF7 && length == 8 &&
        ((data[0] == 0x80 && data[1] == 0 && data[2] == 0) ||
         (data[3] == 0x80 && data[4] == 0 && data[5] == 0) ||
         (data[6] == 0x80 && data[7] == 0));
    if (!ok || invalidSample) failed_ = true;
    return ok && !invalidSample;
  }

  bool WriteRegister(uint8_t reg, uint8_t value) override {
    const bool ok = writeReg(address_, reg, value);
    if (!ok) failed_ = true;
    return ok;
  }
};

struct Vec3 { float x, y, z; };
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

class Compass {
 public:
  float heading = NAN;              // magnetic degrees
  bool online() const { return kind_ != OFF; }

  void tick(uint32_t now, Vec3 gravity, bool gravityValid) {
    if (attempted_ && now - lastMs_ < (online() ? 200UL : 10000UL)) return;
    lastMs_ = now;
    attempted_ = true;

    float previousHeading = heading;
    heading = NAN;
    if (!online()) { probe(); return; }

    const uint8_t addr = kind_ == QMC ? 0x0D : 0x1E;
    uint8_t status;
    if (!readRegs(addr, kind_ == QMC ? 0x06 : 0x09, &status, 1)) { kind_ = OFF; return; }
    if (kind_ == QMC && (status & 2)) return;  // overflow
    if (!(status & (kind_ == QMC ? 5 : 3))) {
      heading = gravityValid && now - lastHeadingMs_ < 600 ? previousHeading : NAN;
      return;
    }
    uint8_t raw[6];
    if (!readRegs(addr, kind_ == QMC ? 0x00 : 0x03, raw, sizeof(raw))) { kind_ = OFF; return; }
    Vec3 reading;
    if (kind_ == QMC) {
      reading = {word(raw[1], raw[0]), word(raw[3], raw[2]), word(raw[5], raw[4])};
    } else {
      reading = {word(raw[0], raw[1]), word(raw[4], raw[5]), word(raw[2], raw[3])};
      if (reading.x == -4096 || reading.y == -4096 || reading.z == -4096) return;
    }
    if (!gravityValid) return;

    // Calibrate in the assembled hull. Apply offsets/scales in native axes,
    // then remap/sign-invert here so both boards use X bow, Y port, Z up.
    const Vec3 offset = {0, 0, 0};
    const Vec3 scale = {1, 1, 1};
    Vec3 magnetic = {(reading.x - offset.x) * scale.x,
                     (reading.y - offset.y) * scale.y,
                     (reading.z - offset.z) * scale.z};
    const float n = sqrtf(dot(magnetic, magnetic));
    if (!within(n, 1, 50000)) return;

    // Smooth the vector, rather than angles, across the 359/0 degree seam.
    if (fieldValid_) {
      magnetic = {field_.x + 0.35f * (magnetic.x - field_.x),
                  field_.y + 0.35f * (magnetic.y - field_.y),
                  field_.z + 0.35f * (magnetic.z - field_.z)};
    }
    field_ = magnetic;
    fieldValid_ = true;
    const float g = sqrtf(dot(gravity, gravity));
    const Vec3 up = {gravity.x / g, gravity.y / g, gravity.z / g};
    const Vec3 port = cross(up, {1, 0, 0});
    if (dot(port, port) < 0.1f) return; // bow nearly vertical
    const Vec3 forward = cross(port, up);
    const float x = dot(magnetic, forward);
    const float y = dot(magnetic, port);
    if (x * x + y * y < 1) return;
    heading = atan2f(y, x) * 57.2957795f;
    if (heading < 0) heading += 360;
    if (heading >= 359.95f) heading = 0;
    lastHeadingMs_ = now;
  }

 private:
  enum Kind : uint8_t { OFF, QMC, HMC };
  Kind kind_ = OFF;
  uint32_t lastMs_ = 0, lastHeadingMs_ = 0;
  bool attempted_ = false, fieldValid_ = false;
  Vec3 field_{};

  static float word(uint8_t high, uint8_t low) {
    return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
  }

  void probe() {
    fieldValid_ = false;
    uint8_t id[3];
    if (readRegs(0x0D, 0x0D, id, 1) && id[0] == 0xFF &&
        writeReg(0x0D, 0x0B, 0x01) && writeReg(0x0D, 0x09, 0x11)) {
      kind_ = QMC;  // QMC5883L, continuous, 10 Hz, 8 gauss
    } else if (readRegs(0x1E, 0x0A, id, 3) && id[0] == 'H' && id[1] == '4' && id[2] == '3' &&
               writeReg(0x1E, 0x00, 0x70) && writeReg(0x1E, 0x01, 0x20) &&
               writeReg(0x1E, 0x02, 0)) {
      kind_ = HMC;  // HMC5883L, continuous, 15 Hz, eight internal averages
    }
  }
};
} // namespace buoy11
