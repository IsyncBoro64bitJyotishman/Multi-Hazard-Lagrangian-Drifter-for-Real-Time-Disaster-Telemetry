#pragma once

#include <Arduino.h>
#include <math.h>

namespace buoy11 {
constexpr float P_DROP_THRESHOLD = 3.0f;       // hPa/hour, 10-minute trend
constexpr float STORM_HUMIDITY_THRESHOLD = 80; // % RH
constexpr float TURBIDITY_THRESHOLD = 400;    // raw ADC counts, calibrate locally
constexpr bool TURBIDITY_RISES_WITH_CLOUDINESS = false;
constexpr float TDS_THRESHOLD = 750;          // v1 ppm estimate, field placeholder
constexpr float SPEED_THRESHOLD = 1.4f;       // m/s over ground
constexpr float TDS_ALERT_MAX = 10000;         // sanity limit for classification only
constexpr uint32_t PRESSURE_STEP_MS = 60000;
constexpr uint8_t PRESSURE_WINDOW_STEPS = 10;
constexpr uint8_t WET_CONFIRM_SAMPLES = 3;
constexpr uint8_t SHOCK_CONFIRM_POLLS = 2;

enum Hazard : uint8_t {
  NORMAL, PRE_STORM, TURBIDITY_SURGE, CONTAMINATION_ALERT, FLOOD_SURGE, HULL_LEAK
};
enum HazardFlag : uint16_t {
  HF_STORM = 1u << 0, HF_TURBID = 1u << 1, HF_TDS = 1u << 2,
  HF_FLOOD = 1u << 3, HF_LEAK = 1u << 4, HF_SHOCK = 1u << 5, HF_TILT = 1u << 6
};

inline bool within(float value, float low, float high) {
  return isfinite(value) && value >= low && value <= high;
}

class HazardEngine {
 public:
  Hazard active = NORMAL;
  uint16_t flags = 0;
  float pressureDropPerHour = NAN;

  // Called once per successful v1 MPU6050 acceleration poll (~50 Hz).
  void motion(float magnitudeG, float tilt, float shockLimit, float tiltLimit,
              uint32_t tiltHoldMs, uint32_t now) {
    if (!within(magnitudeG, 0.05f, 14.0f) || !within(tilt, 0, 90)) {
      resetMotion();
      return;
    }
    filteredTilt_ = isfinite(filteredTilt_) ? filteredTilt_ + 0.25f * (tilt - filteredTilt_) : tilt;
    if (magnitudeG >= shockLimit) {
      if (shockHits_ < SHOCK_CONFIRM_POLLS) ++shockHits_;
      if (shockHits_ == SHOCK_CONFIRM_POLLS) shockSinceSample_ = true;
    } else {
      shockHits_ = 0;
    }

    if (filteredTilt_ >= tiltLimit) {
      if (!tilting_) tiltStartMs_ = now;
      tilting_ = true;
      sustainedTilt_ = now - tiltStartMs_ >= tiltHoldMs;
    } else {
      tilting_ = sustainedTilt_ = false;
    }
  }

  void resetMotion() {
    filteredTilt_ = NAN;
    shockHits_ = 0;
    tilting_ = sustainedTilt_ = false;
  }

  void sample(float turbidity, float tds, float pressure, float humidity, float speed,
              uint32_t now) {
    const bool turbOk = within(turbidity, 1, 1022);
    const bool tdsOk = within(tds, 0, TDS_ALERT_MAX);
    turbFiltered_ = smooth(turbFiltered_, turbidity, turbOk);
    tdsFiltered_ = smooth(tdsFiltered_, tds, tdsOk);

    const bool cloudy = turbOk && (TURBIDITY_RISES_WITH_CLOUDINESS
        ? turbFiltered_ >= TURBIDITY_THRESHOLD : turbFiltered_ <= TURBIDITY_THRESHOLD);
    track(cloudy, turbHits_);
    track(tdsOk && tdsFiltered_ >= TDS_THRESHOLD, tdsHits_);
    track(cloudy && within(speed, SPEED_THRESHOLD, 100), floodHits_);
    updatePressure(pressure, now);

    flags = 0;
    if (turbHits_ >= WET_CONFIRM_SAMPLES) flags |= HF_TURBID;
    if (tdsHits_ >= WET_CONFIRM_SAMPLES) flags |= HF_TDS;
    if (floodHits_ >= WET_CONFIRM_SAMPLES) flags |= HF_FLOOD;
    if (within(humidity, STORM_HUMIDITY_THRESHOLD, 100) &&
        pressureDropPerHour >= P_DROP_THRESHOLD) flags |= HF_STORM;
    if (shockSinceSample_) flags |= HF_SHOCK;
    if (sustainedTilt_) flags |= HF_TILT;
    shockSinceSample_ = false;
    classify();
  }

  // v1 pollLeak() supplies the debounced/latching input. Call every loop.
  void leak(bool confirmed) {
    if (confirmed) flags |= HF_LEAK;
    else flags &= ~HF_LEAK;
    classify();
  }

  bool sustainedTilt() const { return sustainedTilt_; }
  bool shockPending() const { return shockSinceSample_; }

 private:
  float turbFiltered_ = NAN, tdsFiltered_ = NAN, pressureMean_ = NAN;
  uint8_t turbHits_ = 0, tdsHits_ = 0, floodHits_ = 0, shockHits_ = 0;
  float filteredTilt_ = NAN;
  uint32_t tiltStartMs_ = 0;
  bool tilting_ = false, sustainedTilt_ = false, shockSinceSample_ = false;

  // Store the prior ten minute-boundary values. A missing pressure reading
  // restarts the trend so an outage cannot look like a rapid pressure drop.
  float pressures_[PRESSURE_WINDOW_STEPS];
  uint32_t times_[PRESSURE_WINDOW_STEPS];
  uint32_t lastPressureMs_ = 0;
  uint8_t pressureNext_ = 0, pressureCount_ = 0;

  static void track(bool over, uint8_t &hits) {
    if (!over) hits = 0;
    else if (hits < WET_CONFIRM_SAMPLES) ++hits;
  }

  static float smooth(float previous, float value, bool valid) {
    if (!valid) return NAN;
    return isfinite(previous) ? previous + 0.35f * (value - previous) : value;
  }

  void updatePressure(float pressure, uint32_t now) {
    if (!within(pressure, 300, 1100)) {
      pressureNext_ = pressureCount_ = 0;
      pressureMean_ = pressureDropPerHour = NAN;
      return;
    }
    pressureMean_ = smooth(pressureMean_, pressure, true);
    if (pressureCount_ && now - lastPressureMs_ < PRESSURE_STEP_MS) return;
    lastPressureMs_ = now;
    if (pressureCount_ == PRESSURE_WINDOW_STEPS) {
      const uint32_t elapsed = now - times_[pressureNext_];
      pressureDropPerHour = (pressures_[pressureNext_] - pressureMean_) * (3600000.0f / elapsed);
    } else {
      ++pressureCount_;
    }
    pressures_[pressureNext_] = pressureMean_;
    times_[pressureNext_] = now;
    pressureNext_ = (pressureNext_ + 1) % PRESSURE_WINDOW_STEPS;
  }

  void classify() {
    if (flags & HF_LEAK) active = HULL_LEAK;
    else if (flags & HF_FLOOD) active = FLOOD_SURGE;
    else if (flags & HF_TDS) active = CONTAMINATION_ALERT;
    else if (flags & HF_TURBID) active = TURBIDITY_SURGE;
    else if (flags & HF_STORM) active = PRE_STORM;
    else active = NORMAL;
  }
};
}  // namespace buoy11
