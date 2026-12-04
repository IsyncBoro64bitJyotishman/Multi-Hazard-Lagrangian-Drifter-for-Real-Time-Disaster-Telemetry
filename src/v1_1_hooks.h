#pragma once

#include <SPI.h>
#include "field_sensors.h"
#include "gps_tracker.h"
#include "lora_telemetry.h"
#include "mosfet_led.h"
#include "rtc_clock_adapter.h"
#include "sd_blackbox.h"

// Include at the end of the patched v1 .ino. The v1 symbols above this
// include supply water-quality accessors, MPU/MPR polls and the buzzer.
namespace buoy11 {
constexpr uint8_t MOSFET_LED_PIN = 7; // Rewire D7 from the removed modem to the LED.
constexpr uint8_t LORA_NSS = 49, LORA_DIO1 = 2, LORA_RESET = 48, LORA_BUSY = 47;
constexpr uint8_t SD_CS = 53;        // hardware SS must remain an output
constexpr uint8_t TURBIDITY_PIN = A0;
constexpr uint32_t GPS_BAUD = 9600;
constexpr uint32_t TX_INTERVAL_MS = 5000;
constexpr uint32_t SD_LOG_INTERVAL_MS = 5000;
constexpr uint32_t SPI_POWER_GUARD_MS = 75;
constexpr uint32_t SENSOR_SETTLE_MS = 150;
constexpr RadioSettings RF{};       // Set frequency, SF, BW, CR, power, sync in lora_telemetry.h.

enum HealthFlag : uint16_t {
  BAD_TEMP = 1u << 0, BAD_TDS = 1u << 1, BAD_TURB = 1u << 2, BAD_BME = 1u << 3,
  BAD_MPU = 1u << 4, BAD_MAG = 1u << 5, BAD_MPR = 1u << 6, NO_GPS_FIX = 1u << 7,
  RTC_FALLBACK = 1u << 8, BAD_SD = 1u << 9, BAD_LORA = 1u << 10, BAD_BOOT_ID = 1u << 11
};

static GpsTracker gps(Serial1);
static WeatherSensor weather;
static Compass compass;
static LoraTelemetry lora(LORA_NSS, LORA_DIO1, LORA_RESET, LORA_BUSY);
static MosfetLed led(MOSFET_LED_PIN);
static RtcClock rtc;
static SdBlackBox blackBox;
static TelemetrySample latest{};
static uint32_t lastPeriodicMs, lastPowerOpMs, sampleSeq, startupMs;
static bool haveSample, wasLeak, leakNeedsTx, sendingLeak, tiltBuzzed;

// Print one section per loop pass to leave time for the sensor polls.
static bool liveMonitor = true;
static uint8_t monitorLine = 0;
static int monitorTdsAdc = -1;
static float monitorTdsVolts = NAN;

static float medianTurbidity() {
  analogRead(TURBIDITY_PIN);  // Discard first conversion after switching from the TDS ADC channel.
  int a = analogRead(TURBIDITY_PIN);
  int b = analogRead(TURBIDITY_PIN);
  int c = analogRead(TURBIDITY_PIN);
  analogRead(TDS_PIN); // Restore the ADC mux before the next v1 TDS conversion.
  if (a > b) { const int t = a; a = b; b = t; }
  if (b > c) b = c;
  if (a > b) b = a;
  return within(b, 1, 1022) ? b : NAN;
}

static bool confirmedLeak() {
  return leakDetected || (LEAK_LATCH_UNTIL_RESET && leakLatched);
}

static void captureSample(uint32_t now, bool wet, bool periodic) {
  const bool mpuHealthy = mpuOk && mpuFailCount == 0 && imuHasReading;
  const bool mprHealthy = mprOk && mprHasReading && mprFailCount == 0;
  const bool stable = mpuHealthy && gravityUsable;
  const SampleTime time = rtc.stamp(now);
  const DriftFix fix = gps.snapshot();
  const float water = readTemperatureC();
  const float tds = readTdsPpm(water);  // v1 calculation, with the original compensation exactly once.
  const float turbidity = medianTurbidity();
  if (periodic) hazards.sample(turbidity, tds, weather.pressure, weather.humidity, fix.speedMps, now);
  hazards.leak(wet);

  uint16_t health = 0;
  if (!isfinite(water)) health |= BAD_TEMP;
  if (!isfinite(tds) || rawADC == 1023) health |= BAD_TDS;
  if (!isfinite(turbidity)) health |= BAD_TURB;
  if (!isfinite(weather.pressure)) health |= BAD_BME;
  if (!mpuHealthy) health |= BAD_MPU;
  if (!compass.online() || (stable && !isfinite(compass.heading))) health |= BAD_MAG;
  if (!mprHealthy) health |= BAD_MPR;
  if (!fix.hasFix) health |= NO_GPS_FIX;
  if (!time.utcUnix) health |= RTC_FALLBACK;
  if (!blackBox.online()) health |= BAD_SD;
  if (!lora.online()) health |= BAD_LORA;
  if (!rtc.bootOk) health |= BAD_BOOT_ID;

  latest.boot = rtc.bootId;
  latest.seq = ++sampleSeq;
  latest.time = time;
  latest.gps = fix;
  latest.waterC = water;
  latest.tdsPpm = tds;
  latest.turbAdc = turbidity;
  latest.pressure = weather.pressure;
  latest.humidity = weather.humidity;
  latest.airC = weather.temperature;
  latest.pressureDrop = hazards.pressureDropPerHour;
  latest.tilt = mpuHealthy ? tiltDeg : NAN;
  latest.roll = stable ? rollDeg : NAN;
  latest.pitch = stable ? pitchDeg : NAN;
  latest.peakG = peakGSinceSample;
  latest.heading = stable ? compass.heading : NAN;
  latest.leak = wet ? 1 : (mprHealthy ? 0 : -1);
  latest.pad = wet ? (leakDetected ? triggeredPad : leakLatchedPad) : -1;
  latest.hazard = hazards.active;
  latest.hazardFlags = hazards.flags;
  latest.health = health;
  latest.sdLost = blackBox.lost();

  blackBox.enqueue(latest);
  latest.sdLost = blackBox.lost();
  haveSample = true;
  const bool tdsWindowReady = samplesCollected >= SAMPLE_COUNT;
  monitorTdsAdc = tdsWindowReady ? rawADC : -1;
  monitorTdsVolts = tdsWindowReady ? signalVoltage : NAN;
  if (!wqCsvEnabled && (liveMonitor || monitorLine)) monitorLine = 1;
  if (periodic) peakGSinceSample = NAN;
}

// Stage one ASCII row at a time. Only send bytes that fit the hardware UART.
class MonitorRow : public Print {
 public:
  size_t write(uint8_t c) override {
    if (length_ == sizeof(bytes_)) return 0;
    bytes_[length_++] = c;
    return 1;
  }
  void clear() { length_ = sent_ = 0; }
  bool pending() const { return sent_ < length_; }
  void drain() {
    int room = Serial.availableForWrite();
    if (room <= 0 || !pending()) return;
    size_t count = length_ - sent_;
    if (count > static_cast<size_t>(room)) count = room;
    sent_ += Serial.write(bytes_ + sent_, count);
    if (sent_ == length_) clear();
  }
 private:
  uint8_t bytes_[144];
  uint8_t length_ = 0, sent_ = 0;
};
static MonitorRow monitorRow;

static void monitorValue(const __FlashStringHelper *label, float value, uint8_t digits = 2) {
  monitorRow.print(label);
  if (isfinite(value)) monitorRow.print(value, digits);
  else monitorRow.print(F("NA"));
}

static const __FlashStringHelper *monitorHazard(uint8_t code) {
  switch (code) {
    case NORMAL: return F("NORMAL");
    case PRE_STORM: return F("PRE_STORM");
    case TURBIDITY_SURGE: return F("TURBIDITY_SURGE");
    case CONTAMINATION_ALERT: return F("CONTAMINATION_ALERT");
    case FLOOD_SURGE: return F("FLOOD_SURGE");
    case HULL_LEAK: return F("HULL_LEAK");
    default: return F("UNKNOWN");
  }
}

static void monitorFlag(uint16_t flags, uint16_t bit, const __FlashStringHelper *name) {
  if (flags & bit) monitorRow.print(name);
}

static void monitorCoordinate(const __FlashStringHelper *label, int32_t microdegrees, bool valid) {
  monitorRow.print(label);
  if (!valid) {
    monitorRow.print(F("NA"));
    return;
  }
  const uint32_t magnitude = labs(microdegrees);
  char coordinate[16];
  snprintf_P(coordinate, sizeof(coordinate), PSTR("%s%lu.%06lu"),
             microdegrees < 0 ? "-" : "", magnitude / 1000000UL, magnitude % 1000000UL);
  monitorRow.print(coordinate);
}

static void serviceUsbMonitor() {
  if (wqCsvEnabled || !monitorLine) {
    monitorRow.clear();
    return;
  }
  if (monitorRow.pending()) {
    monitorRow.drain();
    return;
  }

  const TelemetrySample &s = latest;
  switch (monitorLine++) {
    case 1:
      monitorRow.print(F("\r\nAQUADRIFTER  |  Boot ")); monitorRow.print(s.boot);
      monitorRow.print(F("  |  Sample ")); monitorRow.print(s.seq);
      monitorRow.print(F("  |  ")); monitorRow.print(monitorHazard(s.hazard));
      break;
    case 2: {
      monitorRow.print(F("Time      "));
      if (s.time.utcUnix) {
        const DateTime utc(s.time.utcUnix);
        char stamp[24];
        snprintf_P(stamp, sizeof(stamp), PSTR("%04u-%02u-%02u %02u:%02u:%02uZ"),
                   unsigned(utc.year()), unsigned(utc.month()), unsigned(utc.day()),
                   unsigned(utc.hour()), unsigned(utc.minute()), unsigned(utc.second()));
        monitorRow.print(stamp);
      } else monitorRow.print(F("UTC unavailable"));
      monitorRow.print(F("  |  Uptime ")); monitorRow.print(s.time.uptimeS);
      monitorRow.print(F(" s"));
      break;
    }
    case 3:
      monitorRow.print(F("Hull      "));
      monitorRow.print(s.leak < 0 ? F("UNKNOWN") : s.leak ? F("LEAK CONFIRMED") : F("Dry"));
      if (s.pad >= 0) { monitorRow.print(F("  |  Electrode ")); monitorRow.print(int(s.pad)); }
      monitorRow.print(F("  |  Flags 0x")); monitorRow.print(s.hazardFlags, HEX);
      if (!s.hazardFlags) monitorRow.print(F("  clear"));
      monitorFlag(s.hazardFlags, HF_STORM, F(" storm"));
      monitorFlag(s.hazardFlags, HF_TURBID, F(" turbidity"));
      monitorFlag(s.hazardFlags, HF_TDS, F(" TDS"));
      monitorFlag(s.hazardFlags, HF_FLOOD, F(" flood"));
      monitorFlag(s.hazardFlags, HF_LEAK, F(" leak"));
      monitorFlag(s.hazardFlags, HF_SHOCK, F(" shock"));
      monitorFlag(s.hazardFlags, HF_TILT, F(" tilt"));
      break;
    case 4:
      monitorRow.print(F("GPS       ")); monitorRow.print(s.gps.hasFix ? F("FIX") : F("NO FIX"));
      monitorValue(F("  |  Satellites "), s.gps.satellites >= 0 ? s.gps.satellites : NAN, 0);
      if (s.gps.hasFix) {
        monitorCoordinate(F("  |  Lat "), s.gps.latE6, true);
        monitorCoordinate(F("  Lon "), s.gps.lonE6, true);
      }
      break;
    case 5:
      monitorValue(F("Drift     "), s.gps.speedMps);
      monitorValue(F(" m/s  |  "), s.gps.speedKmph);
      monitorValue(F(" km/h  |  Magnetic heading "), s.heading, 1);
      monitorRow.print(F(" deg"));
      break;
    case 6:
      monitorValue(F("Water     "), s.waterC);
      monitorValue(F(" C  |  TDS @25 C "), s.tdsPpm, 1);
      monitorValue(F(" ppm  |  Turbidity "), s.turbAdc, 0);
      monitorRow.print(F(" counts"));
      break;
    case 7:
      monitorValue(F("TDS probe Median "), monitorTdsAdc >= 0 ? monitorTdsAdc : NAN, 0);
      monitorValue(F(" counts  |  Signal "), monitorTdsVolts, 3);
      monitorRow.print(F(" V"));
      break;
    case 8:
      monitorValue(F("Weather   "), s.airC);
      monitorValue(F(" C  |  RH "), s.humidity, 1);
      monitorValue(F("%  |  Pressure "), s.pressure, 1);
      monitorValue(F(" hPa  |  Drop "), s.pressureDrop);
      monitorRow.print(F(" hPa/h"));
      break;
    case 9:
      monitorValue(F("Motion    Tilt "), s.tilt, 1);
      monitorValue(F(" deg  |  Roll "), s.roll, 1);
      monitorValue(F(" deg  |  Pitch "), s.pitch, 1);
      monitorValue(F(" deg  |  Peak "), s.peakG, 3);
      monitorRow.print(F(" g"));
      break;
    case 10:
      monitorRow.print(F("Health    0x")); monitorRow.print(s.health, HEX);
      monitorRow.print(s.health ? F("  Check") : F("  All checks clear"));
      monitorFlag(s.health, BAD_TEMP, F(" temp-probe"));
      monitorFlag(s.health, BAD_TDS, F(" TDS"));
      monitorFlag(s.health, BAD_TURB, F(" turbidity"));
      monitorFlag(s.health, BAD_BME, F(" BME280"));
      monitorFlag(s.health, BAD_MPU, F(" MPU6050"));
      monitorFlag(s.health, BAD_MAG, F(" compass"));
      monitorFlag(s.health, BAD_MPR, F(" MPR121"));
      monitorFlag(s.health, NO_GPS_FIX, F(" GPS-fix"));
      monitorFlag(s.health, RTC_FALLBACK, F(" RTC"));
      monitorFlag(s.health, BAD_SD, F(" SD"));
      monitorFlag(s.health, BAD_LORA, F(" LoRa"));
      monitorFlag(s.health, BAD_BOOT_ID, F(" boot-ID"));
      break;
    case 11:
      monitorRow.print(F("Storage   ")); monitorRow.print(blackBox.online() ? F("ONLINE") : F("OFFLINE"));
      monitorRow.print(F("  |  Dropped rows ")); monitorRow.print(blackBox.lost());
      break;
    case 12:
      monitorRow.print(F("Radio     "));
      monitorRow.print(lora.busy() ? F("TRANSMITTING") : lora.online() ? F("READY") : F("OFFLINE"));
      monitorRow.print(F("  |  Local TX completed ")); monitorRow.print(lora.lastDone());
      monitorRow.print(F("  |  Driver code ")); monitorRow.print(lora.lastError());
      break;
    case 13:
      monitorRow.print(F("Outputs   Deck LED ")); monitorRow.print(led.pulsing() ? F("ON") : F("OFF"));
      monitorRow.print(F("  |  Buzzer ")); monitorRow.print(buzzIsOn ? F("ON") : F("OFF"));
      break;
    default:
      monitorLine = 0;
      return;
  }
  monitorRow.println();
  monitorRow.drain();
}

static void handleUsbCommands() {
  if (!Serial.available()) return;
  switch (Serial.read()) {
    case 'h': case '?':
      Serial.println(F("h help | s full snapshot | v live view | d leak pads | r clear leak latch | c water CSV | b buzzer"));
      break;
    case 's':
      if (wqCsvEnabled) Serial.println(F("Turn off water CSV with c to view the snapshot"));
      else if (haveSample) monitorLine = 1;
      else Serial.println(F("Waiting for first sample"));
      break;
    case 'v':
      liveMonitor = !liveMonitor;
      monitorLine = liveMonitor && haveSample && !wqCsvEnabled ? 1 : 0;
      Serial.println(liveMonitor ? F("Live view on") : F("Live view paused"));
      break;
    case 'd': printMprDiag(); break;
    case 'r':
      if (!mprOk || !mprHasReading || mprFailCount || anyLeakPadActive) {
        Serial.println(F("Dry the pads and restore MPR121 readings before clearing."));
      } else {
        leakLatched = false;
        leakLatchedPad = -1;
        Serial.println(F("Leak latch cleared"));
      }
      break;
    case 'c':
      wqCsvEnabled = !wqCsvEnabled;
      if (wqCsvEnabled) {
        monitorRow.clear();
        monitorLine = 0;
        Serial.println(F("UPTIME_MS,TEMP_C,TDS_ADC,VOLTAGE_V,TDS_25_PPM,STATUS"));
      } else if (liveMonitor && haveSample) {
        monitorLine = 1;
      }
      break;
    case 'b': buzzerStart(2, 150, 100); break;
    default: break;
  }
}

static void servicePowerLoads(uint32_t now) {
  const bool quiet = !led.pulsing() && now - lastPowerOpMs >= SPI_POWER_GUARD_MS;
  const uint32_t previousDone = lora.lastDone();
  if (lora.service(now, quiet, RF)) {
    if (sendingLeak && !lora.busy()) {
      if (lora.lastDone() != previousDone) leakNeedsTx = false;
      sendingLeak = false;
    }
    lastPowerOpMs = millis();
    return;
  }
  if (!quiet || lora.busy()) return;

  const bool txDue = haveSample && lora.canSend(now, TX_INTERVAL_MS, leakNeedsTx);
  // Give a fresh hull leak the first eligible radio slot. SD owns the first
  // eligible slot for ordinary samples and may retry without a working radio.
  if (!(leakNeedsTx && txDue) && blackBox.service(now)) {
    lastPowerOpMs = millis();
    return;
  }
  if (txDue) {
    sendingLeak = lora.send(latest) && leakNeedsTx;
    lastPowerOpMs = millis();
  }
}
} // namespace buoy11

void setup() {
  using namespace buoy11;
  led.begin();
  digitalWrite(BUZZER_PIN, BUZZER_OFF_LEVEL);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(LORA_NSS, HIGH);
  pinMode(LORA_NSS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  pinMode(SD_CS, OUTPUT);
  SPI.begin();

  Serial.begin(115200);
  gps.begin(GPS_BAUD);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(2500, true);  // AVR Boards 1.8.8
  // External I2C pull-ups on both sides of the level translator.
  digitalWrite(SDA, LOW);
  digitalWrite(SCL, LOW);
  wqBegin();
  pinMode(TURBIDITY_PIN, INPUT);
  buildLeakMask();
  rtc.begin();

  const uint32_t now = millis();
  startupMs = now;
  lastMpuRetryMs = lastMprRetryMs = now - I2C_RETRY_MS + SENSOR_SETTLE_MS;
  lastPowerOpMs = now;
  lora.begin(now);
  blackBox.begin(SD_CS, rtc.bootId, now);
  Serial.println(F("AQUADRIFTER V2  |  Field telemetry  |  h help, v pause/resume, s snapshot"));
}

void loop() {
  using namespace buoy11;
  gps.tick();
  uint32_t now = millis();
  led.tick(now, lora.online());
  buzzerTick(now);
  handleUsbCommands();

  if (now - startupMs >= SENSOR_SETTLE_MS) {
    tickWaterQuality(now);
    now = millis();
    pollImu(now);
    pollLeak(now);
    weather.tick(now);
    compass.tick(now, gravity, gravityUsable && mpuOk && mpuFailCount == 0);
  }

  now = millis();
  const bool wet = confirmedLeak();
  const bool newLeak = wet && !wasLeak;
  if (newLeak) {
    leakNeedsTx = true;
    buzzerStart(3, 200, 120);
  }
  if (!wet) leakNeedsTx = false;
  wasLeak = wet;

  const bool periodic = !haveSample || now - lastPeriodicMs >= SD_LOG_INTERVAL_MS;
  if (periodic || newLeak) {
    if (periodic) lastPeriodicMs = now;
    if (periodic && hazards.shockPending() && !wet) buzzerStart(1, 700, 0);
    captureSample(now, wet, periodic);
  }
  if (hazards.sustainedTilt() && !tiltBuzzed && !wet) buzzerStart(2, 300, 150);
  tiltBuzzed = hazards.sustainedTilt();

  servicePowerLoads(millis());
  led.tick(millis(), lora.online());
  serviceUsbMonitor();
  if (wqCsvEnabled) { calculateTDS(); broadcastData(); }
}
