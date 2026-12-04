/* AQUADRIFTER Drift Buoy V2 | Arduino Mega 2560
   v1 water-quality math, LoRa/SD, GPS, DS3231 and field hazards.
   Wiring and module settings are in README_v1_1_Integration.md. */
#include <Arduino.h>
#include <Wire.h>
#include "field_sensors.h"
#include <Adafruit_MPR121.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ====================================================================
//  SECTION 1 - CONFIG  (everything you are likely to tune is here)
// ====================================================================

// Original active buzzer on D8.
const uint8_t BUZZER_PIN = 8;
const uint8_t BUZZER_ON_LEVEL = HIGH;
const uint8_t BUZZER_OFF_LEVEL = LOW;

static buoy11::HazardEngine hazards;
const unsigned long IMU_POLL_MS     = 20UL;    // 50 Hz so short shocks are not missed
const unsigned long LEAK_POLL_MS    = 100UL;
const unsigned long I2C_RETRY_MS    = 10000UL; // re-probe a missing device this often
const unsigned long WQ_RETRY_MS     = 10000UL; // re-probe a missing DS18B20 this often
// DS3231 has fixed address 0x68. Wire MPU6050 AD0 high to its logic rail.
const uint8_t MPU_ADDR_PRIMARY = 0x69;
const float   MPU_LSB_PER_G     = 4096.0f;     // +/-8 g range (set in mpuInit)
const uint8_t MPR_ADDR_PRIMARY  = 0x5A;        // also tries 0x5B..0x5D

// MPR121 leak pads: list the ELE channels (0-11) that have a pad wired to them.
// Unused channels must NOT be listed (a floating input can read as "touched").
const uint8_t LEAK_PADS[] = { 0, 1, 2 };
const uint8_t LEAK_PAD_COUNT = sizeof(LEAK_PADS) / sizeof(LEAK_PADS[0]);
// Touch / release thresholds (counts below baseline). Long wires change how much
// the reading moves, so tune with the  d  command: wet a pad and watch "delta".
const uint8_t LEAK_TOUCH_THRESHOLD   = 12;
const uint8_t LEAK_RELEASE_THRESHOLD = 6;
const uint8_t LEAK_CONFIRM_READS     = 2;      // consecutive polls before "leak"
// MPR121 baseline slowly adapts to a pad that stays wet, so "touched" can clear
// after a while even though water is still there. true = keep reporting the leak
// in packets until reset (r command or reboot).
const bool    LEAK_LATCH_UNTIL_RESET = true;

#define MPR121_SET_THRESHOLDS(t, r) mpr.setThresholds((t), (r))
// ---- Alerts ---------------------------------------------------------
const float         SHOCK_G_THRESHOLD   = 2.0f;     // |a| in g (1.0 g = at rest)
const float         TILT_DEG_THRESHOLD  = 45.0f;    // degrees from vertical
const unsigned long TILT_HOLD_MS        = 1500UL;   // tilt must persist this long

// ====================================================================
//  SECTION 2 - DATA STRUCTURES & STATE
// ====================================================================

// ---- IMU ---------------------------------------------------------------
bool          mpuOk            = false;
uint8_t       mpuAddr          = 0;
uint8_t       mpuFailCount     = 0;
unsigned long lastImuPollMs    = 0;
unsigned long lastMpuRetryMs   = 0;
float         accelMagG        = NAN;    // total acceleration, g
float         tiltDeg          = NAN;    // degrees from vertical (Z axis)
float         peakGSinceSample    = NAN;
bool imuHasReading = false, gravityUsable = false;
uint32_t mpuWakeMs = 0;
buoy11::Vec3 gravity{};
float rollDeg = NAN, pitchDeg = NAN;
// ---- Leak (MPR121) -----------------------------------------------------
Adafruit_MPR121 mpr;
bool          mprOk            = false;
uint8_t       mprAddr          = 0;
uint8_t       mprFailCount     = 0;
unsigned long lastLeakPollMs   = 0;
unsigned long lastMprRetryMs   = 0;
uint16_t      leakPadMask      = 0;
uint8_t leakPadHits[12]{};
bool anyLeakPadActive = false, mprHasReading = false;
bool          leakDetected     = false;
bool          leakPrev         = false;
int8_t        triggeredPad     = -1;
bool          leakLatched      = false;
int8_t        leakLatchedPad   = -1;
// ---- Buzzer (non-blocking beep sequencer) -------------------------------
bool          buzzActive   = false;
bool          buzzIsOn     = false;
uint8_t       buzzBeepsLeft = 0;
unsigned long buzzOnMs = 0, buzzOffMs = 0, buzzPhaseStartMs = 0, buzzPhaseLenMs = 0;

bool          wqCsvEnabled = false;     // your 1 Hz CSV, toggle with  c

// ====================================================================
//  SECTION 3 - EXISTING TEMPERATURE + TDS CODE  (YOUR TESTED CODE)
//  ------------------------------------------------------------------
// The v1 TDS constants, ADC path, median, polynomial and calibration remain here.
// DS18B20 acquisition uses an externally powered probe with a timed conversion.

// ===== BEGIN YOUR EXISTING CODE =====================================

// ---------------- PIN CONFIGURATION ----------------

#define TDS_PIN A1
#define TEMP_PIN 9

// ---------------- ADC CONFIGURATION ----------------     

const float ADC_REFERENCE = 5.00;
const float ADC_MAX = 1023.0;

// ---------------- TDS CONFIGURATION ----------------

const float TDS_K_VALUE = 1.000;
const float TEMP_COEFFICIENT = 0.020;
const float TDS_FACTOR = 0.50;

// ---------------- SAMPLING CONFIGURATION ----------------

const byte SAMPLE_COUNT = 31;

const unsigned long TDS_SAMPLE_INTERVAL = 40;
const unsigned long OUTPUT_INTERVAL = 1000;
const unsigned long TEMP_SAMPLE_INTERVAL = 1000;

// ---------------- SENSOR OBJECT & STATE ----------------

buoy11::WaterProbe waterProbe(TEMP_PIN);

bool temperatureValid = false;
bool tdsReady = false;

int analogBuffer[SAMPLE_COUNT];

byte bufferIndex = 0;
byte samplesCollected = 0;

int rawADC = 0;

float waterTemperature = NAN;
float signalVoltage = 0.0;
float tdsValue = NAN;

unsigned long lastTDSSample = 0;
unsigned long lastTempSample = 0;
unsigned long lastOutput = 0;

// =========================================================
//                    MEDIAN FILTER
// =========================================================

int getMedian(int *input, byte size)
{
  int sorted[SAMPLE_COUNT];

  for (byte i = 0; i < size; i++)
  {
    sorted[i] = input[i];
  }

  for (byte i = 0; i < size - 1; i++)
  {
    for (byte j = 0; j < size - i - 1; j++)
    {
      if (sorted[j] > sorted[j + 1])
      {
        int temp = sorted[j];

        sorted[j] = sorted[j + 1];
        sorted[j + 1] = temp;
      }
    }
  }

  return sorted[size / 2];
}

// =========================================================
//                TEMPERATURE ACQUISITION
// =========================================================

void updateTemperature()
{
  waterProbe.tick(millis(), TEMP_SAMPLE_INTERVAL, WQ_RETRY_MS,
                  temperatureValid, waterTemperature, lastTempSample);
}

// =========================================================
//                    TDS SAMPLING
// =========================================================

void sampleTDS()
{
  unsigned long now = millis();

  if (now - lastTDSSample >= TDS_SAMPLE_INTERVAL)
  {
    lastTDSSample = now;

    int reading = analogRead(TDS_PIN);

    analogBuffer[bufferIndex] = reading;

    bufferIndex++;

    if (bufferIndex >= SAMPLE_COUNT)
    {
      bufferIndex = 0;
    }

    if (samplesCollected < SAMPLE_COUNT)
    {
      samplesCollected++;
    }
  }
}

// =========================================================
//                    TDS CALCULATION
// =========================================================

void calculateTDS()
{
  if (samplesCollected < SAMPLE_COUNT)
  {
    tdsReady = false;
    return;
  }

  rawADC = getMedian(analogBuffer, SAMPLE_COUNT);

  signalVoltage =
      rawADC * ADC_REFERENCE / ADC_MAX;

  if (!temperatureValid)
  {
    tdsReady = false;
    tdsValue = NAN;
    return;
  }

  // Temperature compensation to 25 C

  float compensationCoefficient =
      1.0 + TEMP_COEFFICIENT *
      (waterTemperature - 25.0);

  float compensatedVoltage =
      signalVoltage / compensationCoefficient;

  // Conductivity estimation polynomial

  float ecValue =
      (133.42 * compensatedVoltage *
       compensatedVoltage * compensatedVoltage)
      -
      (255.86 * compensatedVoltage *
       compensatedVoltage)
      +
      (857.39 * compensatedVoltage);

  // Estimated TDS in ppm

  tdsValue =
      ecValue * TDS_FACTOR * TDS_K_VALUE;

  if (tdsValue < 0)
  {
    tdsValue = 0;
  }

  tdsReady = true;
}

// =========================================================
//                    SERIAL TELEMETRY
//   (your 1 Hz CSV - off by default, toggle with  c)
// =========================================================

void broadcastData()
{
  unsigned long now = millis();

  if (now - lastOutput >= OUTPUT_INTERVAL)
  {
    lastOutput = now;

    Serial.print(now);
    Serial.print(",");

    // Temperature

    if (temperatureValid)
    {
      Serial.print(waterTemperature, 2);
    }
    else
    {
      Serial.print("NA");
    }

    Serial.print(",");

    // Raw ADC

    if (samplesCollected >= SAMPLE_COUNT)
    {
      Serial.print(rawADC);
    }
    else
    {
      Serial.print("WARMING");
    }

    Serial.print(",");

    // Voltage

    if (samplesCollected >= SAMPLE_COUNT)
    {
      Serial.print(signalVoltage, 3);
    }
    else
    {
      Serial.print("NA");
    }

    Serial.print(",");

    // Temperature-compensated TDS

    if (tdsReady)
    {
      Serial.print(tdsValue, 1);
    }
    else
    {
      Serial.print("NA");
    }

    Serial.print(",");

    // Status

    if (!temperatureValid)
    {
      Serial.println("TEMP_ERROR");
    }
    else if (!tdsReady)
    {
      Serial.println("INITIALIZING");
    }
    else
    {
      Serial.println("OK");
    }
  }
}

// ===== END YOUR EXISTING CODE =======================================

static void wqBegin()
{
  analogReference(DEFAULT);
  pinMode(TDS_PIN, INPUT);
}

static void tickWaterQuality(unsigned long now)
{
  (void)now;
  updateTemperature();
  sampleTDS();
}

// ---- The two functions the rest of the sketch uses --------------------
// Latest valid water temperature in C, or NAN.
float readTemperatureC()
{
  return temperatureValid ? waterTemperature : NAN;
}

// Temperature-compensated TDS in ppm, or NAN.
// currentTempC is accepted for the requested interface, but your
// calculateTDS() already compensates using waterTemperature, which is the
// very same value readTemperatureC() returns - so it is not used again here
// (your maths stays exactly as you tested it).
float readTdsPpm(float currentTempC)
{
  (void)currentTempC;
  calculateTDS();
  return tdsReady ? tdsValue : NAN;
}


// ====================================================================
//  SECTION 5 - IMU & LEAK HELPERS
// ====================================================================

static bool i2cPing(uint8_t addr)
{
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// ---- MPU6050 (raw register access) --------------------------------------
static bool mpuWriteReg(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool mpuInit()
{
  mpuAddr = MPU_ADDR_PRIMARY;
  uint8_t who = 0;
  if (!mpuReadRegs(0x75, &who, 1) || who != 0x68) return false;
  if (!mpuWriteReg(0x6B, 0x01) || !mpuWriteReg(0x1A, 0x03) ||
      !mpuWriteReg(0x1C, 0x10)) return false;  // v1 PLL, DLPF and +/-8 g range
  mpuWakeMs = millis();
  mpuFailCount = 0;
  return true;
}

// Reads the accelerometer ~50 Hz, updates accelMagG / tiltDeg, tracks peaks,
// and raises the shock / tilt flags. Never blocks, never loops forever.
static void pollImu(unsigned long now)
{
  if (!mpuOk) {
    if ((unsigned long)(now - lastMpuRetryMs) >= I2C_RETRY_MS) {
      lastMpuRetryMs = now;
      mpuOk = mpuInit();
      if (mpuOk) Serial.println(F("[INFO] MPU6050 online"));
      else       Serial.println(F("[WARN] MPU6050 missing at 0x69; check AD0"));
    }
    return;
  }
  if (now - mpuWakeMs < 50 ||
      now - lastImuPollMs < IMU_POLL_MS) return;
  lastImuPollMs = now;

  uint8_t raw[6];
  if (!mpuReadRegs(0x3B, raw, 6)) {
    gravityUsable = imuHasReading = false;
    hazards.resetMotion();
    if (++mpuFailCount >= 5) {
      mpuOk = false;
      accelMagG = NAN;
      tiltDeg = NAN;
      lastMpuRetryMs = now;
      Serial.println(F("[WARN] MPU6050 stopped responding - monitoring OFF, retrying"));
    }
    return;
  }
  mpuFailCount = 0;

  const int16_t rx = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
  const int16_t ry = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
  const int16_t rz = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
  const float ax = rx / MPU_LSB_PER_G;
  const float ay = ry / MPU_LSB_PER_G;
  const float az = rz / MPU_LSB_PER_G;

  // Z axis is assumed to run up through the buoy. Tilt is the angle between Z
  // and gravity (sign of Z ignored so an upside-down mount still works).
  const float horiz = sqrt(ax * ax + ay * ay);
  accelMagG = sqrt(ax * ax + ay * ay + az * az);
  tiltDeg   = atan2(horiz, fabs(az)) * 57.2957795f;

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
  } else gravityUsable = false;
}

// ---- MPR121 leak pads -------------------------------------------------------
static void buildLeakMask()
{
  leakPadMask = 0;
  for (uint8_t i = 0; i < LEAK_PAD_COUNT; i++) {
    if (LEAK_PADS[i] < 12) {
      leakPadMask |= ((uint16_t)1 << LEAK_PADS[i]);
    } else {
      Serial.print(F("[WARN] LEAK_PADS entry ignored (must be 0-11): "));
      Serial.println(LEAK_PADS[i]);
    }
  }
}

static bool mprInit()
{
  const uint8_t candidates[4] = { MPR_ADDR_PRIMARY, 0x5B, 0x5C, 0x5D };
  for (uint8_t i = 0; i < 4; i++) {
    if (!i2cPing(candidates[i])) continue;
    if (!mpr.begin(candidates[i])) continue;
    mprAddr = candidates[i];
    MPR121_SET_THRESHOLDS(LEAK_TOUCH_THRESHOLD, LEAK_RELEASE_THRESHOLD);
    Serial.print(F("[INFO] MPR121 found at 0x"));
    Serial.print(mprAddr, HEX);
    Serial.print(F(", thresholds touch/release = "));
    Serial.print(LEAK_TOUCH_THRESHOLD);
    Serial.print('/');
    Serial.println(LEAK_RELEASE_THRESHOLD);
    return true;
  }
  return false;
}

// Reads the touch-status register directly so an I2C failure is DETECTED.
// (Some library versions return 0xFFFF on a dead bus, which would look like
//  "every pad is wet" - a false leak alarm.)
static bool mprReadTouched(uint16_t &mask)
{
  Wire.beginTransmission(mprAddr);
  Wire.write((uint8_t)0x00);                         // touch status, low byte
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mprAddr, (uint8_t)2) != 2) return false;
  const uint8_t lo = Wire.read();
  const uint8_t hi = Wire.read();
  mask = (uint16_t)((((uint16_t)hi << 8) | lo) & 0x0FFF);
  return true;
}

static void pollLeak(unsigned long now)
{
  if (!mprOk) {
    leakDetected = false;
    triggeredPad = -1;
    mprHasReading = false;
    anyLeakPadActive = false;
    memset(leakPadHits, 0, sizeof(leakPadHits));
    if ((unsigned long)(now - lastMprRetryMs) >= I2C_RETRY_MS) {
      lastMprRetryMs = now;
      mprOk = mprInit();
      if (mprOk) Serial.println(F("[INFO] MPR121 online"));
      else       Serial.println(F("[WARN] MPR121 not responding (0x5A-0x5D) - LEAK MONITORING OFF, retrying"));
    }
    return;
  }
  if ((unsigned long)(now - lastLeakPollMs) < LEAK_POLL_MS) return;
  lastLeakPollMs = now;

  uint16_t mask = 0;
  if (!mprReadTouched(mask)) {
    mprHasReading = false;
    memset(leakPadHits, 0, sizeof(leakPadHits));
    if (++mprFailCount >= 3) {
      mprOk = false;
      leakDetected = false;
      triggeredPad = -1;
      lastMprRetryMs = now;
      Serial.println(F("[WARN] MPR121 stopped responding - LEAK MONITORING OFF, retrying"));
    }
    return;
  }
  mprFailCount = 0;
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
    if (!leakLatched) { leakLatched = true; leakLatchedPad = pad; }
  } else {
    triggeredPad = -1;
  }
  leakDetected = nowLeak;

  if (leakDetected && !leakPrev) {
    Serial.print(F("[LEAK] pad P"));
    Serial.print((int)triggeredPad);
    Serial.println(F(" tripped"));
  } else if (!leakDetected && leakPrev) {
    Serial.println(F("[LEAK] pad released (latched flag stays until r)"));
  }
  leakPrev = leakDetected;
}

static void printMprDiag()
{
  if (!mprOk) { Serial.println(F("[WARN] MPR121 offline")); return; }
  uint16_t mask = 0;
  mprReadTouched(mask);
  Serial.print(F("[MPR] touched mask = 0b"));
  Serial.println(mask, BIN);
  Serial.println(F("[MPR] * = listed in LEAK_PADS.  delta = baseline - filtered (touch when > touch threshold)"));
  for (uint8_t i = 0; i < 12; i++) {
    const int base = (int)mpr.baselineData(i);
    const int filt = (int)mpr.filteredData(i);
    Serial.print(F("  ELE"));
    Serial.print(i);
    Serial.print((leakPadMask & ((uint16_t)1 << i)) ? '*' : ' ');
    Serial.print(F(" base="));
    Serial.print(base);
    Serial.print(F(" filt="));
    Serial.print(filt);
    Serial.print(F(" delta="));
    Serial.println(base - filt);
  }
}

// ====================================================================
//  SECTION 6 - BUZZER (non-blocking)
// ====================================================================

static void buzzerStart(uint8_t beeps, unsigned long onMs, unsigned long offMs)
{
  if (beeps == 0) return;
  buzzBeepsLeft = beeps;
  buzzOnMs  = onMs;
  buzzOffMs = offMs;
  buzzActive = true;
  buzzIsOn = true;
  digitalWrite(BUZZER_PIN, BUZZER_ON_LEVEL);
  buzzPhaseStartMs = millis();
  buzzPhaseLenMs   = onMs;
}

static void buzzerTick(unsigned long now)
{
  if (!buzzActive) return;
  if ((unsigned long)(now - buzzPhaseStartMs) < buzzPhaseLenMs) return;
  if (buzzIsOn) {
    digitalWrite(BUZZER_PIN, BUZZER_OFF_LEVEL);
    buzzIsOn = false;
    if (buzzBeepsLeft > 0) buzzBeepsLeft--;
    if (buzzBeepsLeft == 0) { buzzActive = false; return; }
    buzzPhaseStartMs = now;
    buzzPhaseLenMs   = buzzOffMs;
  } else {
    digitalWrite(BUZZER_PIN, BUZZER_ON_LEVEL);
    buzzIsOn = true;
    buzzPhaseStartMs = now;
    buzzPhaseLenMs   = buzzOnMs;
  }
}

#include "v1_1_hooks.h"  // v1.1 setup() and loop()
