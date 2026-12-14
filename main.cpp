// LOLIN D1 mini ESP8266 shore receiver.
#define SHORE_CLOUD 1
#define EXTENDED_WIDGETS 1

#include <Arduino.h>
#include <SoftwareSerial.h>
#include "receiver.h"

#if SHORE_CLOUD
#include "thingProperties.h"
#endif

constexpr uint32_t HAT_BAUD = 9600;
constexpr uint32_t STALE_MS = 15000;
constexpr int HAT_RX_GPIO = 14;        // D5, receives HAT TXD

SoftwareSerial hat;
AqdReader reader;
layoutA::Packet candidate{}, latest{}, screen{};
uint32_t receivedAt, missing, duplicates, overruns, bytesIn;
bool seen, live, newScreen;
uint8_t row = layoutA::rows;

#if SHORE_CLOUD
static const char *hazardName(uint8_t h) {
  static const char *const names[] = {
    "NORMAL", "PRE_STORM", "TURBIDITY_SURGE",
    "CONTAMINATION_ALERT", "FLOOD_SURGE", "HULL_LEAK"
  };
  return names[h];
}

static void publishLatest() {
  if (!live) {
    shoreStatus = seen ? "STALE | last values held" : "WAITING FOR BUOY";
    gpsCurrent = false;
    return;
  }

  const auto &s = latest;
  char status[224];
  snprintf(status, sizeof(status),
    "%s | %s | %s | Leak %s | health 0x%04X | W %s / TDS %s",
    s.stamp, hazardName(s.hazard), s.rtc ? "RTC" : "UPTIME",
    s.leak < 0 ? "unknown" : s.leak ? "wet" : "dry", unsigned(s.health),
    isfinite(s.water) ? "OK" : "NA", isfinite(s.tds) ? "OK" : "NA");
  shoreStatus = status;
  gpsCurrent = s.fix;

  if (s.fix) {
    buoyPosition = Location(s.lat / 1000000.0, s.lon / 1000000.0);
  }
  if (isfinite(s.water)) waterC = s.water;
  if (isfinite(s.tds)) tdsPpm = s.tds;

#if EXTENDED_WIDGETS
  if (isfinite(s.turb)) turbidityAdc = s.turb;
  if (isfinite(s.volts)) probeVolts = s.volts;
  if (isfinite(s.air)) airC = s.air;
  if (isfinite(s.rh)) humidityPct = s.rh;
  if (isfinite(s.pressure)) pressureHpa = s.pressure;
  if (isfinite(s.drop)) pressureDrop = s.drop;
  if (s.fix && isfinite(s.mps)) driftMps = s.mps;
  if (s.fix && isfinite(s.kmh)) driftKmh = s.kmh;
  if (isfinite(s.heading)) headingDeg = s.heading;
  if (isfinite(s.tilt)) tiltDeg = s.tilt;
  if (isfinite(s.roll)) rollDeg = s.roll;
  if (isfinite(s.pitch)) pitchDeg = s.pitch;
  if (isfinite(s.peak)) peakG = s.peak;
  if (isfinite(s.internal)) hullC = s.internal;

  probeAdc = s.adc;
  satellites = s.sats;
  leakPad = s.pad;
  hazardFlags = s.flags;
  healthFlags = s.health;
  radioCode = s.error;
  sdOnline = s.sd;
  deckLed = s.led;
  buzzerOn = s.buzz;

  char details[235];
  snprintf(details, sizeof(details),
    "Boot %lu TX %lu sample %lu up %lus | radio %u done %lu SD lost %lu | shore gaps %lu dup %lu invalid %lu UART overflow %lu",
    (unsigned long)s.boot, (unsigned long)s.tx, (unsigned long)s.seq,
    (unsigned long)s.uptime, unsigned(s.radio), (unsigned long)s.done,
    (unsigned long)s.lost, (unsigned long)missing,
    (unsigned long)duplicates, (unsigned long)reader.rejected,
    (unsigned long)overruns);
  stationDetails = details;
#endif
}
#endif

static void acceptFrame() {
  if (seen && candidate.boot != latest.boot) {
    missing = duplicates = 0;
  } else if (seen) {
    uint32_t delta = candidate.tx - latest.tx;
    if (!delta) {
      ++duplicates;
      return;
    }
    if (delta >= 0x80000000UL) return;
    missing += delta - 1;
  }

  latest = candidate;
  seen = live = newScreen = true;
  receivedAt = millis();
#if SHORE_CLOUD
  publishLatest();
#endif
}

static void serviceRadio() {
  if (hat.overflow()) ++overruns;

  for (unsigned i = 0; i < 512 && hat.available(); ++i) {
    const int b = hat.read();
    if (b < 0) break;
    ++bytesIn;
    if (reader.push(uint8_t(b), candidate)) acceptFrame();
  }
}

static void serviceDisplay() {
  if (row == layoutA::rows && newScreen) {
    screen = latest;
    newScreen = false;
    row = 0;
  }

  if (row < layoutA::rows) {
    layoutA::render(Serial, screen, row++);
    if (row == layoutA::rows) {
      Serial.printf(
        "[SHORE] TX %lu | gaps %lu | duplicates %lu | rejected %lu | UART overflows %lu\r\n\r\n",
        (unsigned long)screen.tx, (unsigned long)missing,
        (unsigned long)duplicates, (unsigned long)reader.rejected,
        (unsigned long)overruns);
    }
  }
}

void setup() {
  Serial.begin(115200);
  hat.begin(HAT_BAUD, SWSERIAL_8N1, HAT_RX_GPIO, -1, false, 512, 2048);
  Serial.println(F("AQUADRIFTER SHORE | D5 RX | waiting for AQD1"));

#if SHORE_CLOUD
  initProperties();
  publishLatest();
  setDebugMessageLevel(DBG_INFO);
  ArduinoCloud.begin(ArduinoIoTPreferredConnection);
  ArduinoCloud.printDebugInfo();
#endif
}

void loop() {
  serviceRadio();

  uint32_t now = millis();
  if (live && now - receivedAt >= STALE_MS) {
    live = false;
    Serial.println(F("[SHORE] STALE | no new TX for 15 seconds"));
#if SHORE_CLOUD
    publishLatest();
#endif
  }

  static uint32_t lastReport;
  if (!live && now - lastReport >= STALE_MS) {
    lastReport = now;
    Serial.printf("[SHORE] waiting | UART bytes %lu | rejected %lu | overflows %lu\r\n",
      (unsigned long)bytesIn, (unsigned long)reader.rejected,
      (unsigned long)overruns);
  }

  serviceDisplay();
#if SHORE_CLOUD
  ArduinoCloud.update();
#endif
  yield();
}
