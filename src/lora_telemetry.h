#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include <hal/Arduino/ArduinoHal.h>
#include <avr/pgmspace.h>
#include <stdio.h>
#include "gps_tracker.h"
#include "rtc_clock_adapter.h"

namespace buoy11 {
constexpr uint16_t RADIO_PAYLOAD_MAX = 255;
constexpr uint32_t RADIO_RETRY_MS = 15000;

struct RadioSettings {
  uint32_t frequency = 433920000;   // Hz
  uint32_t bandwidth = 125000;     // Hz
  uint8_t spreadingFactor = 7;
  uint8_t codingRate = 5;          // 4/5
  int8_t txPower = 5;             // conducted dBm. Verify installed ERP locally.
  uint8_t syncWord = 0x12;
  uint16_t preambleLength = 8;
  RadioLibTCXOVoltage_t tcxo = RadioLibTCXOVoltage_t::VoltageNone;  // crystal module
  bool dio2RfSwitch = true;       // check breakout schematic
  bool useLdo = false;           // internal DC-DC when supported by module
};

struct TelemetrySample {
  uint32_t boot;
  uint32_t seq;
  SampleTime time;
  DriftFix gps;
  float waterC, tdsPpm, turbAdc, pressure, humidity, airC, pressureDrop;
  float tilt, roll, pitch, peakG, heading;
  int8_t leak, pad;   // leak: -1 unknown, 0 dry, 1 wet; pad -1 = none/unknown
  uint8_t hazard;
  uint16_t hazardFlags, health;
  uint32_t sdLost;
};

class FrameWriter {
 public:
  FrameWriter(char *buffer, size_t capacity) : buffer_(buffer), capacity_(capacity) {}

  template <typename... Args> void add(PGM_P format, Args... args) {
    if (!ok_) return;
    const int count = snprintf_P(buffer_ + length_, capacity_ - length_, format, args...);
    if (count < 0 || static_cast<size_t>(count) >= capacity_ - length_) ok_ = false;
    else length_ += count;
  }

  void quantity(float value, float multiplier) {
    if (isfinite(value) && fabsf(value) <= 1000000.0f && multiplier <= 1000) {
      add(PSTR(",%ld"), lroundf(value * multiplier));
    } else {
      add(PSTR(",-"));
    }
  }

  void coordinate(int32_t e6, bool valid) {
    if (!valid) { add(PSTR(",-")); return; }
    const uint32_t absE6 = labs(e6);
    add(PSTR(",%s%lu.%06lu"), e6 < 0 ? "-" : "", absE6 / 1000000UL, absE6 % 1000000UL);
  }

  size_t length() const { return ok_ ? length_ : 0; }

 private:
  char *buffer_;
  size_t capacity_, length_ = 0;
  bool ok_ = true;
};

inline size_t formatSample(char *buffer, size_t capacity, const TelemetrySample &s,
                           bool radio = false, uint32_t txSeq = 0) {
  FrameWriter out(buffer, capacity);
  if (radio) out.add(PSTR("B11,%lu,"), static_cast<unsigned long>(txSeq));
  out.add(PSTR("%lu,%lu,"), static_cast<unsigned long>(s.boot), static_cast<unsigned long>(s.seq));
  if (s.time.utcUnix) out.add(PSTR("%lu"), static_cast<unsigned long>(s.time.utcUnix));
  else out.add(PSTR("-"));
  out.add(PSTR(",%lu,%u"), static_cast<unsigned long>(s.time.uptimeS), static_cast<unsigned>(s.gps.hasFix));
  out.coordinate(s.gps.latE6, s.gps.hasFix);
  out.coordinate(s.gps.lonE6, s.gps.hasFix);
  out.quantity(s.gps.speedMps, 100);
  out.quantity(s.gps.satellites < 0 ? NAN : s.gps.satellites, 1);
  out.quantity(s.waterC, 100);
  out.quantity(s.tdsPpm, 10);
  out.quantity(s.turbAdc, 1);
  out.quantity(s.pressure, 10);
  out.quantity(s.humidity, 10);
  out.quantity(s.airC, 100);
  out.quantity(s.pressureDrop, 100);
  out.quantity(s.tilt, 10);
  out.quantity(s.roll, 10);
  out.quantity(s.pitch, 10);
  out.quantity(s.peakG, 1000);
  out.quantity(s.heading, 10);
  if (s.leak < 0) out.add(PSTR(",-"));
  else out.add(PSTR(",%d"), static_cast<int>(s.leak));
  if (s.pad < 0) out.add(PSTR(",-"));
  else out.add(PSTR(",%d"), static_cast<int>(s.pad));
  out.add(PSTR(",%u,%04X,%04X,%lu"), static_cast<unsigned>(s.hazard),
          static_cast<unsigned>(s.hazardFlags), static_cast<unsigned>(s.health),
          static_cast<unsigned long>(s.sdLost));
  return out.length();
}

// RadioLib 8.0.0's SX126x launchMode() waits indefinitely if BUSY sticks
// after SetTx. Stage with the library, then use its bounded SetTx command
// and the SX1268 hardware TX watchdog. DIO2 handles the RF switch if fitted.
class TimedSx1268 : public SX1268 {
 public:
  explicit TimedSx1268(Module *mod) : SX1268(mod) {}

  int16_t startTimedTransmit(const uint8_t *data, size_t size, uint32_t timeoutMs) {
    RadioModeConfig_t mode{};
    mode.transmit.data = data;
    mode.transmit.len = size;
    const int16_t state = stageMode(RADIOLIB_RADIO_MODE_TX, &mode);
    if (state != RADIOLIB_ERR_NONE) return state;
    return setTx(timeoutMs * 64UL);  // SX1268 timeout unit: 15.625 us.
  }
};

class LoraTelemetry {
 public:
  LoraTelemetry(uint8_t cs, uint8_t dio1, uint8_t reset, uint8_t busy)
      : hal_(SPI), module_(&hal_, cs, dio1, reset, busy), radio_(&module_),
        dio1_(dio1), reset_(reset), busy_(busy) {}

  void begin(uint32_t now) {
    // Start after the supply rail has had time to settle.
    nextInitMs_ = now + 400;
    pinMode(busy_, INPUT);
    digitalWrite(reset_, HIGH);
    pinMode(reset_, OUTPUT);
    radio_.resetOnStartup = false; // sequenced below, without RadioLib's retry loop
    module_.spiConfig.timeout = 40; // bound individual SPI BUSY waits
  }

  bool online() const { return ready_; }
  bool busy() const { return transmitting_; }
  int16_t lastError() const { return lastError_; }
  uint32_t lastDone() const { return done_; }

  // Call every loop. Only retry initialization when the shared bus/power
  // scheduler allows it. Returns true if a radio SPI operation took place.
  bool service(uint32_t now, bool canInit, const RadioSettings &settings) {
    if (!ready_) {
      if (!canInit || static_cast<int32_t>(now - nextInitMs_) < 0) return false;
      if (initPhase_ == 0) {
        digitalWrite(reset_, LOW);
        initPhase_ = 1;
        nextInitMs_ = now + 2;
        return false;
      }
      if (initPhase_ == 1) {
        digitalWrite(reset_, HIGH);
        initPhase_ = 2;
        nextInitMs_ = now + 20;
        return false;
      }
      initPhase_ = 0;
      if (digitalRead(busy_) == HIGH) {
        fault(RADIOLIB_ERR_SPI_CMD_TIMEOUT);
        return false;
      }
      ConfigLoRa_t config;
      config.frequency = settings.frequency;
      config.bandwidth = settings.bandwidth;
      config.spreadingFactor = settings.spreadingFactor;
      config.codingRate = settings.codingRate;
      config.power = settings.txPower;
      config.syncWord = settings.syncWord;
      config.preambleLength = settings.preambleLength;
      radio_.tcxoVoltage = settings.tcxo;
      radio_.useRegulatorLDO = settings.useLdo;
      lastError_ = radio_.begin(config);
      if (!lastError_ && !settings.dio2RfSwitch) lastError_ = radio_.setDio2AsRfSwitch(false);
      ready_ = lastError_ == RADIOLIB_ERR_NONE;
      nextInitMs_ = millis() + RADIO_RETRY_MS;
      return true;
    }

    if (!transmitting_) return false;
    const bool irq = digitalRead(dio1_) == HIGH;
    if (!irq && now - txStartMs_ < txDeadlineMs_) return false;
    int16_t state = irq ? radio_.checkIrq(RADIOLIB_IRQ_TX_DONE) : 0;
    const int16_t cleanup = radio_.finishTransmit();
    transmitting_ = false;
    if (state != 1) {
      fault(state < 0 ? state : RADIOLIB_ERR_TX_TIMEOUT);
    } else if (cleanup != RADIOLIB_ERR_NONE) {
      fault(cleanup);
    } else {
      ++done_;
      lastError_ = RADIOLIB_ERR_NONE;
    }
    return true;
  }

  // An urgent packet can skip the application interval. Duty guard always applies.
  bool canSend(uint32_t now, uint32_t interval, bool urgent) const {
    const uint32_t elapsed = now - txStartMs_;
    return ready_ && !transmitting_ &&
           (!attemptedTx_ || (elapsed >= txCooldownMs_ && (urgent || elapsed >= interval)));
  }

  bool send(const TelemetrySample &sample) {
    const size_t size = formatSample(frame_, sizeof(frame_), sample, true, ++txSeq_);
    attemptedTx_ = true;
    txStartMs_ = millis();
    if (size == 0 || size > RADIO_PAYLOAD_MAX) {
      fault(RADIOLIB_ERR_PACKET_TOO_LONG);
      return false;
    }
    const uint32_t airtimeMs = (radio_.getTimeOnAir(size) + 999UL) / 1000UL;
    if (!airtimeMs) {
      fault(RADIOLIB_ERR_SPI_CMD_FAILED);
      return false;
    }
    const uint32_t radioTimeoutMs = airtimeMs + 100;
    txDeadlineMs_ = airtimeMs + 250;
    const int16_t state = radio_.startTimedTransmit(
        reinterpret_cast<const uint8_t *>(frame_), size, radioTimeoutMs);
    txStartMs_ = millis();
    // Guard the entire worst-case hardware TX budget, including on error.
    txCooldownMs_ = 10UL * radioTimeoutMs;
    if (state != RADIOLIB_ERR_NONE) {
      radio_.finishTransmit();
      fault(state);
      return false;
    }
    transmitting_ = true;
    return true;
  }

 private:
  ArduinoHal hal_;
  Module module_;
  TimedSx1268 radio_;
  const uint8_t dio1_, reset_, busy_;
  uint8_t initPhase_ = 0;
  char frame_[RADIO_PAYLOAD_MAX + 1];
  uint32_t nextInitMs_ = 0, txCooldownMs_ = 0, txStartMs_ = 0, txDeadlineMs_ = 0;
  uint32_t txSeq_ = 0, done_ = 0;
  int16_t lastError_ = 0;
  bool ready_ = false, transmitting_ = false, attemptedTx_ = false;

  void fault(int16_t error) {
    ready_ = false;
    initPhase_ = 0;
    lastError_ = error;
    nextInitMs_ = millis() + RADIO_RETRY_MS;
  }
};
} // namespace buoy11
