#!/usr/bin/env python3
"""Apply the documented drop-in edits to the supplied Aeronyx v1, creating a new sketch."""
import argparse
from hashlib import sha256
from pathlib import Path
import shutil

# Source line numbers refer to Pasted text(1).txt. Newline style may vary.
BASELINE = "5cc069faa475d10bbf84f51f9d4a39c07f6f0e802d32f9962ba5124f449aeab0"
EDITS = [
    (1, 25, """/* AERONYX Drift Buoy v1.1 | Arduino Mega 2560
   v1 water-quality math, LoRa/SD, GPS, DS3231 and field hazards.
   Wiring and module settings are in README_v1_1_Integration.md. */"""),
    (28, 28, '#include "field_sensors.h"'),
    (30, 30, ""),
    (39, 119, """// Original active buzzer on D8.
const uint8_t BUZZER_PIN = 8;
const uint8_t BUZZER_ON_LEVEL = HIGH;
const uint8_t BUZZER_OFF_LEVEL = LOW;

static buoy11::HazardEngine hazards;"""),
    (124, 125, """// DS3231 has fixed address 0x68. Wire MPU6050 AD0 high to its logic rail.
const uint8_t MPU_ADDR_PRIMARY = 0x69;"""),
    (143, 151, "#define MPR121_SET_THRESHOLDS(t, r) mpr.setThresholds((t), (r))"),
    (156, 192, ""),
    (198, 220, ""),
    (230, 235, """bool imuHasReading = false, gravityUsable = false;
uint32_t mpuWakeMs = 0;
buoy11::Vec3 gravity{};
float rollDeg = NAN, pitchDeg = NAN;"""),
    (244, 244, """uint8_t leakPadHits[12]{};
bool anyLeakPadActive = false, mprHasReading = false;"""),
    (250, 259, ""),
    (266, 292, ""),
    (298, 306, """// The v1 TDS constants, ADC path, median, polynomial and calibration remain here.
// DS18B20 acquisition uses an externally powered probe with a timed conversion."""),
    (334, 342, """// ---------------- SENSOR OBJECT & STATE ----------------

buoy11::WaterProbe waterProbe(TEMP_PIN);

bool temperatureValid = false;"""),
    (394, 423, """void updateTemperature()
{
  waterProbe.tick(millis(), TEMP_SAMPLE_INTERVAL, WQ_RETRY_MS,
                  temperatureValid, waterTemperature, lastTempSample);
}"""),
    (599, 653, """static void wqBegin()
{
  analogReference(DEFAULT);
  pinMode(TDS_PIN, INPUT);
}

static void tickWaterQuality(unsigned long now)
{
  (void)now;
  updateTemperature();
  sampleTDS();
}"""),
    (674, 769, ""),
    (800, 819, """static bool mpuInit()
{
  mpuAddr = MPU_ADDR_PRIMARY;
  uint8_t who = 0;
  if (!mpuReadRegs(0x75, &who, 1) || who != 0x68) return false;
  if (!mpuWriteReg(0x6B, 0x01) || !mpuWriteReg(0x1A, 0x03) ||
      !mpuWriteReg(0x1C, 0x10)) return false;  // v1 PLL, DLPF and +/-8 g range
  mpuWakeMs = millis();
  mpuFailCount = 0;
  return true;
}"""),
    (830, 830, """      else       Serial.println(F("[WARN] MPU6050 missing at 0x69; check AD0"));"""),
    (834, 834, """  if (now - mpuWakeMs < 50 ||
      now - lastImuPollMs < IMU_POLL_MS) return;"""),
    (838, 838, """  if (!mpuReadRegs(0x3B, raw, 6)) {
    gravityUsable = imuHasReading = false;
    hazards.resetMotion();"""),
    (843, 843, ""),
    (862, 876, """  tiltDeg   = atan2(horiz, fabs(az)) * 57.2957795f;

  imuHasReading = buoy11::within(accelMagG, 0.05f, 14.0f);
  if (imuHasReading && (isnan(peakGSinceSample) || accelMagG > peakGSinceSample)) {
    peakGSinceSample = accelMagG;
  }
  hazards.motion(accelMagG, tiltDeg, SHOCK_G_THRESHOLD, TILT_DEG_THRESHOLD, TILT_HOLD_MS, now);

  // Use near-1 g readings as the gravity direction for attitude/heading.
  const bool usable = buoy11::within(accelMagG, 0.75f, 1.25f);
  if (usable) {
    const buoy11::Vec3 unit = {ax / accelMagG, ay / accelMagG, az / accelMagG};
    if (!gravityUsable) gravity = unit;
    else gravity = {gravity.x + 0.2f * (unit.x - gravity.x),
                    gravity.y + 0.2f * (unit.y - gravity.y),
                    gravity.z + 0.2f * (unit.z - gravity.z)};
    const float norm = sqrtf(buoy11::dot(gravity, gravity));
    gravityUsable = norm >= 0.5f;
    if (gravityUsable) {
      rollDeg = atan2f(gravity.y, gravity.z) * 57.2957795f;
      pitchDeg = atan2f(-gravity.x, hypotf(gravity.y, gravity.z)) * 57.2957795f;
    }
  } else gravityUsable = false;"""),
    (932, 932, """    mprHasReading = false;
    anyLeakPadActive = false;
    memset(leakPadHits, 0, sizeof(leakPadHits));"""),
    (945, 945, """  if (!mprReadTouched(mask)) {
    mprHasReading = false;
    memset(leakPadHits, 0, sizeof(leakPadHits));"""),
    (950, 950, ""),
    (956, 970, """  mprFailCount = 0;
  mprHasReading = true;
  const uint16_t active = mask & leakPadMask;
  anyLeakPadActive = active != 0;
  int8_t pad = -1;
  for (uint8_t i = 0; i < 12; ++i) {
    if (!(active & (1u << i))) leakPadHits[i] = 0;
    else if (leakPadHits[i] < LEAK_CONFIRM_READS) ++leakPadHits[i];
    if (pad < 0 && leakPadHits[i] >= LEAK_CONFIRM_READS) pad = i;
  }
  const bool nowLeak = pad >= 0;
  if (nowLeak) {
    triggeredPad = pad;
    if (!leakLatched) { leakLatched = true; leakLatchedPad = pad; }"""),
    (1045, 1844, '#include "v1_1_hooks.h"  // v1.1 setup() and loop()'),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Original unedited v1 .ino or pasted .txt")
    parser.add_argument("destination", type=Path, help="Path to a new sketch folder")
    args = parser.parse_args()
    lines = args.source.read_text(encoding="utf-8-sig").splitlines()
    if sha256("\n".join(lines).encode()).hexdigest() != BASELINE:
        parser.error("This v1 differs from the attachment. Use the manual edits in the guide.")
    if args.destination.exists():
        parser.error("Choose a new destination folder so the original sketch stays intact.")
    for start, end, code in reversed(EDITS):
        lines[start - 1:end] = code.splitlines()
    args.destination.mkdir(parents=True)
    sketch = args.destination / (args.destination.name + ".ino")
    sketch.write_text("\n".join(lines) + "\n", encoding="utf-8")
    for header in Path(__file__).resolve().parent.glob("*.h"):
        shutil.copyfile(header, args.destination / header.name)
    print(sketch)


if __name__ == "__main__":
    main()
