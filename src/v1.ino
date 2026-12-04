/*
  =====================================================================
   AERONYX DRIFT BUOY - TELEMETRY CONTROLLER
   Arduino Mega 2560 + Sensor Shield v5
  =====================================================================
   Water quality : analog TDS (A1) + DS18B20 (D4)  <- YOUR tested code
   IMU           : MPU6050 on I2C (0x68, falls back to 0x69)
   Leak sensor   : MPR121 on I2C (0x5A) -> pads in the battery bay
   Modem         : SIM800A on Serial1 (TX1 = 18, RX1 = 19), power-gated
                   by an IRLB1834 MOSFET on D7
   Buzzer        : D8
   USB debug     : Serial @ 115200  (type  h  for the command list)

   Libraries (Library Manager):
     - Adafruit MPR121   (also installs Adafruit BusIO)
     - 7semi DS18B20     (the same one your existing sketch uses)
   Wire is built in. The MPU6050 is read directly over I2C (no library).

   SAFE FIRST RUN
     The sketch boots in DRY-RUN mode: nothing is sent, the modem stays
     powered off, and every SMS that WOULD be sent is printed to USB as
     [DRY-SMS]. Fill in ALERT_PHONE, then type  l  in the Serial Monitor
     (or set SMS_LIVE_DEFAULT to 1) to go live.
  =====================================================================
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_MPR121.h>
#include <7semi_DS18B20.h>      // same library your existing water-quality code uses
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ====================================================================
//  SECTION 1 - CONFIG  (everything you are likely to tune is here)
// ====================================================================

// ---- Operating mode: pick ONE ---------------------------------------
#define EXHIBITION_FAST_MODE 1   // short windows, modem kept on  -> live demos
#define BATCH_60S_MODE       2   // 60 s windows, modem power-gated -> real runs
#define OPERATING_MODE       BATCH_60S_MODE     // <-- change this line

#if OPERATING_MODE == EXHIBITION_FAST_MODE
  const unsigned long SAMPLE_INTERVAL_MS = 3000UL;    // sensor snapshot
  const unsigned long BATCH_WINDOW_MS    = 15000UL;   // one summary SMS per window
#elif OPERATING_MODE == BATCH_60S_MODE
  const unsigned long SAMPLE_INTERVAL_MS = 5000UL;    // 5000 or 10000 both fit
  const unsigned long BATCH_WINDOW_MS    = 60000UL;
#else
  #error "OPERATING_MODE must be EXHIBITION_FAST_MODE or BATCH_60S_MODE"
#endif

#define BATCH_MAX_SAMPLES 24     // fixed SRAM buffer (window / interval + 2 must fit)
static_assert((BATCH_WINDOW_MS / SAMPLE_INTERVAL_MS) + 2 <= BATCH_MAX_SAMPLES,
              "BATCH_MAX_SAMPLES too small for this window / sample interval");

// ---- Modem power policy ---------------------------------------------
//  -1 = follow the operating mode (fast mode: always on, 60 s mode: gated)
//   0 = power-gate the modem between sends
//   1 = ALWAYS_ON_MODEM (modem stays powered, fastest sends)
// Can also be toggled at run time with the  o  command.
#define ALWAYS_ON_MODEM  -1

#if   ALWAYS_ON_MODEM == 1
  #define MODEM_ALWAYS_ON_START true
#elif ALWAYS_ON_MODEM == 0
  #define MODEM_ALWAYS_ON_START false
#elif OPERATING_MODE == EXHIBITION_FAST_MODE
  #define MODEM_ALWAYS_ON_START true
#else
  #define MODEM_ALWAYS_ON_START false
#endif

// ---- Pins (TDS_PIN / TEMP_PIN live in your code, Section 3) ----------
const uint8_t MOSFET_GATE_PIN  = 7;      // IRLB1834 gate (low-side switch, see notes)
const uint8_t BUZZER_PIN       = 8;
const uint8_t MOSFET_ON_LEVEL  = HIGH;   // gate level that POWERS the modem
const uint8_t MOSFET_OFF_LEVEL = (MOSFET_ON_LEVEL == HIGH) ? LOW : HIGH;
const uint8_t BUZZER_ON_LEVEL  = HIGH;   // active buzzer
const uint8_t BUZZER_OFF_LEVEL = (BUZZER_ON_LEVEL == HIGH) ? LOW : HIGH;

// ---- SMS / modem ----------------------------------------------------
#define SMS_LIVE_DEFAULT  1              // 0 = DRY RUN (USB only), 1 = real SMS
const char ALERT_PHONE[] = "+XXXXXXXXXXXX";     // <-- international format, e.g. +14155550123
const unsigned long MODEM_BAUD = 9600UL;
#define SMS_MAX_LEN     160              // single-SMS limit (GSM-7)
#define SMS_QUEUE_SIZE  4

// Modem link: SoftwareSerial. On a Mega the RX pin must be a pin-change pin
// (10-13, 50-53, A8-A15); D10 is fine. Hardware Serial1 is NOT used.
#define GSM_RX_PIN  10                   // Mega D10  <-  modem TXD
#define GSM_TX_PIN  11                   // Mega D11  ->  modem RXD
SoftwareSerial SIM900A(GSM_RX_PIN, GSM_TX_PIN);       // (RX, TX)

// After power-on the modem needs time to boot and attach to the network. Your bench
// modem was already on and registered; a power-gated one is not. Raise this if the
// first send after power-up answers +CMS ERROR (or keep the modem on with the 'o' command).
const unsigned long MODEM_BOOT_WAIT_MS    = 10000UL;
#define MODEM_SEND_WAKEUP_AT  1                       // one plain "AT" just before the wait ends
const unsigned long MODEM_WAKE_AT_LEAD_MS = 1000UL;
static_assert(MODEM_BOOT_WAIT_MS > MODEM_WAKE_AT_LEAD_MS, "MODEM_BOOT_WAIT_MS too short");

// SMS sequence delays: identical to the working bench sketch.
const unsigned long SMS_STEP1_WAIT_MS   = 1000UL;     // after AT+CMGF=1
const unsigned long SMS_STEP2_WAIT_MS   = 1000UL;     // after AT+CMGS="<phone>"
const unsigned long SMS_STEP3_WAIT_MS   = 100UL;      // after the message body
const unsigned long SMS_STEP4_WAIT_MS   = 1000UL;     // after CTRL+Z (modem power stays ON)
const unsigned long SMS_CONFIRM_WAIT_MS = 20000UL;    // wait this long for "+CMGS:" (slow = fine)
const unsigned long SMS_RETRY_GAP_MS    = 5000UL;     // pause before retrying after an ERROR
const uint8_t       GSM_TX_CHUNK        = 8;          // bytes per loop pass (SoftwareSerial TX blocks ~1 ms/byte)

const unsigned long MODEM_POWERDOWN_WAIT_MS = 4000UL; // AT+CPOWD=1 grace time
const unsigned long MODEM_LINGER_MS         = 3000UL; // stay on briefly after a send
const unsigned long MODEM_MIN_OFF_MS        = 2000UL; // let the supply rail discharge
const unsigned long MODEM_RETRY_DELAY_MS    = 20000UL;// back-off after repeated errors
const uint8_t       SMS_MAX_ATTEMPTS        = 3;      // per queued message
const bool          MIRROR_MODEM_TO_USB     = true;   // show every modem line as [RX<]
// ---- Sensors --------------------------------------------------------
const unsigned long IMU_POLL_MS     = 20UL;    // 50 Hz so short shocks are not missed
const unsigned long LEAK_POLL_MS    = 100UL;
const unsigned long I2C_RETRY_MS    = 10000UL; // re-probe a missing device this often
const unsigned long WQ_RETRY_MS     = 10000UL; // re-probe a missing DS18B20 this often
const uint8_t MPU_ADDR_PRIMARY  = 0x68;
const uint8_t MPU_ADDR_FALLBACK = 0x69;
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

// If the MPR121 name differs in your library version, change it here
// (newer Adafruit_MPR121 versions also offer setThresholds; the old spelling
//  still compiles with a deprecation warning).
#define MPR121_SET_THRESHOLDS(t, r)  mpr.setThreshholds((t), (r))

// Optional: switch off the Mega's internal I2C pull-ups (they pull to 5 V).
// Only do this if your breakouts already have their own pull-ups to 3.3 V.
#define DISABLE_MEGA_I2C_PULLUPS  0

// ---- Alerts ---------------------------------------------------------
const float         SHOCK_G_THRESHOLD   = 2.0f;     // |a| in g (1.0 g = at rest)
const float         TILT_DEG_THRESHOLD  = 45.0f;    // degrees from vertical
const unsigned long TILT_HOLD_MS        = 1500UL;   // tilt must persist this long
const unsigned long ALERT_COOLDOWN_MS   = 60000UL;  // per alert type (30000-60000 typical)
const uint8_t       MAX_ALERT_SMS_PER_HOUR = 10;    // hard cap, protects SMS credit

// ---- Debug ----------------------------------------------------------
const unsigned long STATUS_PRINT_MS = 5000UL;       // [LIVE] line on USB, 0 = off

/*
  ---------------------------------------------------------------------
   MOSFET POWER-GATE NOTES  (IRLB1834, N-channel, logic level)
  ---------------------------------------------------------------------
   LOW-SIDE (what this sketch assumes):
       modem GND -> MOSFET drain,  MOSFET source -> system GND,
       gate <- D7 through ~100-220 ohm, plus 10 k gate-to-GND pulldown so the
       modem is OFF while the Mega boots/resets.  Gate HIGH = modem powered.
       (If you wired it differently, flip MOSFET_ON_LEVEL.)

   WHY NOT HIGH-SIDE WITH THIS PART:
       Switching the +rail with an N-FET needs the gate several volts ABOVE the
       source (the ~4 V modem rail). A 5 V pin cannot do that, so the FET would
       sit half-on and overheat. High-side needs a P-channel FET or a gate driver.

   LOW-SIDE TRADE-OFF:
       While OFF, the modem's GND floats. Any signal wire still tied to the Mega
       (TX1/RX1 via level shifter or divider) can back-feed through the modem's
       protection diodes and half-power it. The sketch calls Serial1.end() when
       the modem is off so TX1 goes high-Z; also check that your level shifter
       does not pull the modem RX line high while off.

   COMMON GROUND:
       Mega GND, buck GND, sensor GNDs and the MOSFET SOURCE are one node.
       Only the modem's own GND return goes through the switch. Never put the
       MOSFET between the buck's GND and the Mega's GND.

   SIM800A boards that need a PWRKEY pulse are not handled: this code assumes
   the module boots as soon as power is applied.
  ---------------------------------------------------------------------
*/

// ====================================================================
//  SECTION 2 - DATA STRUCTURES & STATE
// ====================================================================

// ---- Batch buffer (fixed size, no String, no heap) -------------------
struct Sample {
  float  tempC;        // NAN = no valid reading
  float  tdsPpm;       // NAN = no valid reading
  float  maxG;         // peak |a| since previous sample  (NAN = no IMU data)
  float  maxTiltDeg;   // peak tilt since previous sample (NAN = no IMU data)
  int8_t leakPad;      // -1 = dry, otherwise the ELE channel that tripped
};
Sample        batch[BATCH_MAX_SAMPLES];
uint8_t       batchCount         = 0;
unsigned long batchWindowStartMs = 0;
unsigned long lastSampleMs       = 0;

// ---- Outgoing SMS queue ----------------------------------------------
struct SmsMsg {
  char    text[SMS_MAX_LEN + 1];
  uint8_t attempts;
};
SmsMsg  smsQueue[SMS_QUEUE_SIZE];
uint8_t smsQHead  = 0;
uint8_t smsQCount = 0;
bool    smsLive   = (SMS_LIVE_DEFAULT != 0);

// ---- IMU ---------------------------------------------------------------
bool          mpuOk            = false;
uint8_t       mpuAddr          = 0;
uint8_t       mpuFailCount     = 0;
unsigned long lastImuPollMs    = 0;
unsigned long lastMpuRetryMs   = 0;
float         accelMagG        = NAN;    // total acceleration, g
float         tiltDeg          = NAN;    // degrees from vertical (Z axis)
float         peakGSinceSample    = NAN;
float         peakTiltSinceSample = NAN;
bool          shockPending     = false;
float         shockPeakG       = 0.0f;
bool          tiltOver         = false;
unsigned long tiltOverSinceMs  = 0;

// ---- Leak (MPR121) -----------------------------------------------------
Adafruit_MPR121 mpr;
bool          mprOk            = false;
uint8_t       mprAddr          = 0;
uint8_t       mprFailCount     = 0;
unsigned long lastLeakPollMs   = 0;
unsigned long lastMprRetryMs   = 0;
uint16_t      leakPadMask      = 0;
uint8_t       leakHits         = 0;
bool          leakDetected     = false;
bool          leakPrev         = false;
int8_t        triggeredPad     = -1;
bool          leakLatched      = false;
int8_t        leakLatchedPad   = -1;
int8_t        leakPadSinceSample = -1;

// ---- Alerts ------------------------------------------------------------
enum AlertType : uint8_t { ALERT_LEAK = 0, ALERT_SHOCK = 1, ALERT_TILT = 2, ALERT_TYPE_COUNT = 3 };
bool          alertSentOnce[ALERT_TYPE_COUNT] = { false, false, false };
unsigned long lastAlertMs[ALERT_TYPE_COUNT]   = { 0, 0, 0 };
unsigned long alertHourStartMs = 0;
uint8_t       alertsThisHour   = 0;
bool          alertBudgetWarned = false;

// ---- Buzzer (non-blocking beep sequencer) -------------------------------
bool          buzzActive   = false;
bool          buzzIsOn     = false;
uint8_t       buzzBeepsLeft = 0;
unsigned long buzzOnMs = 0, buzzOffMs = 0, buzzPhaseStartMs = 0, buzzPhaseLenMs = 0;

// ---- Modem state machine ------------------------------------------------
enum ModemState : uint8_t {
  MS_OFF, MS_BOOT_WAIT, MS_READY,
  MS_SMS_CMGF, MS_SMS_CMGS, MS_SMS_BODY, MS_SMS_CTRLZ, MS_SMS_CONFIRM,
  MS_POWERING_DOWN
};
#define RX_BUF_SIZE 96
uint8_t       modemState        = MS_OFF;
unsigned long modemStateSinceMs = 0;
unsigned long modemOffSinceMs   = 0;     // when the modem was last cut
unsigned long modemOffHoldMs    = 0;     // minimum time to stay off after that
bool          modemCmdSent      = false;
bool          modemAlwaysOn     = MODEM_ALWAYS_ON_START;
bool          modemHeard        = false; // diagnostics only: any byte received since power-on
uint8_t       modemConsecFails  = 0;
unsigned long smsRetryHoldMs    = 0;
uint8_t       smsTxIndex        = 0;
bool          smsBodyDone       = false;
unsigned long smsBodyDoneMs     = 0;
bool          smsSawSent        = false; // "+CMGS:" seen
bool          smsSawError       = false; // "ERROR" / "+CMS ERROR" seen
char          rxBuf[RX_BUF_SIZE];
uint8_t       rxLen             = 0;
char          mirBuf[64];
uint8_t       mirLen            = 0;
// ---- Misc ----------------------------------------------------------------
unsigned long lastStatusMs = 0;
bool          wqCsvEnabled = false;     // your 1 Hz CSV, toggle with  c

// ====================================================================
//  SECTION 3 - EXISTING TEMPERATURE + TDS CODE  (YOUR TESTED CODE)
//  ------------------------------------------------------------------
//  Everything between BEGIN / END below is your code. The compensation
//  and TDS maths are untouched. Only these things moved:
//    - #include <7semi_DS18B20.h> is in the include block at the top
//    - setup() contents became wqBegin() further down, and the two
//      "while (1) delay(1000)" halts became [WARN] + retry so a missing
//      probe can never hang the buoy
//    - loop() contents are driven by tickWaterQuality() below
//  To update your calibration later, edit ONLY inside BEGIN/END.
// ====================================================================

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

// ---------------- SENSOR OBJECT ----------------

DS18B20_7semi sensor(TEMP_PIN);

// ---------------- VARIABLES ----------------

uint8_t deviceAddress[8];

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
  unsigned long now = millis();

  if (now - lastTempSample >= TEMP_SAMPLE_INTERVAL)
  {
    lastTempSample = now;

    if (sensor.getAddress(0, deviceAddress))
    {
      float reading = sensor.readTemperature(deviceAddress);

      if (!isnan(reading) &&
          reading >= -10.0 &&
          reading <= 85.0)
      {
        waterTemperature = reading;
        temperatureValid = true;
      }
      else
      {
        temperatureValid = false;
      }
    }
    else
    {
      temperatureValid = false;
    }
  }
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

// ---- Glue between your code and the buoy ------------------------------
bool          tempSensorReady     = false;
unsigned long lastWqRetryMs       = 0;
unsigned long maxTempReadBlockMs  = 0;
bool          tempBlockWarned     = false;

static bool wqInitTempSensor()
{
  if (!sensor.begin()) return false;
  uint8_t count = sensor.searchDevices();
  Serial.print(F("[INFO] DS18B20 devices found: "));
  Serial.println(count);
  if (count == 0 || !sensor.getAddress(0, deviceAddress)) return false;
  return true;
}

// Was your setup(): same init, but no infinite halt.
static void wqBegin()
{
  analogReference(DEFAULT);
  pinMode(TDS_PIN, INPUT);

  tempSensorReady = wqInitTempSensor();
  if (tempSensorReady) {
    Serial.println(F("[INFO] DS18B20 initialised, TDS channel ready"));
  } else {
    Serial.println(F("[WARN] DS18B20 not found - T and TDS will read NA (TDS needs temperature). Retrying every 10 s."));
  }
}

// Call every loop(): runs your non-blocking samplers.
static void tickWaterQuality(unsigned long now)
{
  if (!tempSensorReady) {
    temperatureValid = false;
    if ((unsigned long)(now - lastWqRetryMs) >= WQ_RETRY_MS) {
      lastWqRetryMs = now;
      tempSensorReady = wqInitTempSensor();
      if (tempSensorReady) Serial.println(F("[INFO] DS18B20 recovered"));
      else                 Serial.println(F("[WARN] DS18B20 still missing"));
    }
  } else {
    const unsigned long t0 = millis();
    updateTemperature();
    const unsigned long dt = millis() - t0;
    if (dt > maxTempReadBlockMs) maxTempReadBlockMs = dt;
    if (dt > 150UL && !tempBlockWarned) {
      tempBlockWarned = true;
      Serial.print(F("[WARN] DS18B20 read blocked the loop for "));
      Serial.print(dt);
      Serial.println(F(" ms - shock detection is blind during that time. Consider a longer TEMP_SAMPLE_INTERVAL."));
    }
  }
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
//  SECTION 4 - FORMAT / PRINT HELPERS
// ====================================================================

static void copyStr(char *dst, size_t n, const char *src)
{
  strncpy(dst, src, n - 1);
  dst[n - 1] = '\0';
}

// AVR snprintf has no %f, so floats go through dtostrf().
static void fmtFloat(char *dst, size_t n, float v, uint8_t decimals)
{
  if (isnan(v)) { copyStr(dst, n, "NA"); return; }
  if (v >  99999.0f) v =  99999.0f;
  if (v < -9999.0f)  v = -9999.0f;
  char tmp[16];
  dtostrf(v, 1, decimals, tmp);
  copyStr(dst, n, tmp);
}

static void fmtTempSeg(char *dst, size_t n, float v)            // "24.5C"
{
  if (isnan(v)) { copyStr(dst, n, "NA"); return; }
  char t[12];
  fmtFloat(t, sizeof(t), v, 1);
  snprintf_P(dst, n, PSTR("%sC"), t);
}

static void fmtTdsSeg(char *dst, size_t n, float v)             // "186ppm"
{
  if (isnan(v)) { copyStr(dst, n, "NA"); return; }
  snprintf_P(dst, n, PSTR("%ldppm"), lround(v));
}

static void fmtTempRange(char *dst, size_t n, float lo, float hi)   // "24.5-24.8C" ("24.6C" if no spread)
{
  if (isnan(lo) || isnan(hi)) { copyStr(dst, n, "NA"); return; }
  char a[12], b[12];
  fmtFloat(a, sizeof(a), lo, 1);
  fmtFloat(b, sizeof(b), hi, 1);
  if (strcmp(a, b) == 0) snprintf_P(dst, n, PSTR("%sC"), a);
  else                   snprintf_P(dst, n, PSTR("%s-%sC"), a, b);
}

static void fmtTdsRange(char *dst, size_t n, float lo, float hi)    // "182-186ppm" ("184ppm" if no spread)
{
  if (isnan(lo) || isnan(hi)) { copyStr(dst, n, "NA"); return; }
  const long a = lround(lo);
  const long b = lround(hi);
  if (a == b) snprintf_P(dst, n, PSTR("%ldppm"), a);
  else        snprintf_P(dst, n, PSTR("%ld-%ldppm"), a, b);
}

static void fmtTiltSeg(char *dst, size_t n, float v)            // "6deg"
{
  if (isnan(v)) { copyStr(dst, n, "NA"); return; }
  snprintf_P(dst, n, PSTR("%ddeg"), (int)lround(v));
}

static void fmtLeakSeg(char *dst, size_t n, bool leak, int8_t pad, bool sensorOk)
{
  if (leak) {
    if (pad >= 0) snprintf_P(dst, n, PSTR("YES P%d"), (int)pad);
    else          copyStr(dst, n, "YES");
  } else {
    copyStr(dst, n, sensorOk ? "NO" : "NA");     // NA = leak sensor offline
  }
}

static void printFloatOrNA(float v, uint8_t decimals)
{
  if (isnan(v)) Serial.print(F("NA"));
  else          Serial.print(v, decimals);
}

static int freeRam()
{
#if defined(__AVR__)
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
#else
  return -1;
#endif
}

static bool phoneLooksValid()
{
  const size_t n = strlen(ALERT_PHONE);
  if (n < 8 || n > 16 || ALERT_PHONE[0] != '+') return false;
  for (size_t i = 1; i < n; i++) {
    if (ALERT_PHONE[i] < '0' || ALERT_PHONE[i] > '9') return false;
  }
  return true;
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
  const uint8_t candidates[2] = { MPU_ADDR_PRIMARY, MPU_ADDR_FALLBACK };
  for (uint8_t i = 0; i < 2; i++) {
    if (!i2cPing(candidates[i])) continue;
    mpuAddr = candidates[i];
    if (!mpuWriteReg(0x6B, 0x01)) continue;     // PWR_MGMT_1: wake up, PLL clock
    delay(30);                                  // short, init-only wait
    mpuWriteReg(0x1A, 0x03);                    // CONFIG: digital low-pass ~44 Hz
    if (!mpuWriteReg(0x1C, 0x10)) continue;     // ACCEL_CONFIG: +/-8 g
    uint8_t who = 0;
    mpuReadRegs(0x75, &who, 1);                 // WHO_AM_I (clones report other IDs)
    Serial.print(F("[INFO] MPU6050 found at 0x"));
    Serial.print(mpuAddr, HEX);
    Serial.print(F(", WHO_AM_I=0x"));
    Serial.println(who, HEX);
    return true;
  }
  return false;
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
      else       Serial.println(F("[WARN] MPU6050 not responding on 0x68/0x69 - shock/tilt monitoring OFF, retrying"));
    }
    return;
  }
  if ((unsigned long)(now - lastImuPollMs) < IMU_POLL_MS) return;
  lastImuPollMs = now;

  uint8_t raw[6];
  if (!mpuReadRegs(0x3B, raw, 6)) {
    if (++mpuFailCount >= 5) {
      mpuOk = false;
      accelMagG = NAN;
      tiltDeg = NAN;
      tiltOver = false;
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

  if (isnan(peakGSinceSample)    || accelMagG > peakGSinceSample)    peakGSinceSample    = accelMagG;
  if (isnan(peakTiltSinceSample) || tiltDeg   > peakTiltSinceSample) peakTiltSinceSample = tiltDeg;

  if (accelMagG >= SHOCK_G_THRESHOLD) {
    shockPending = true;
    if (accelMagG > shockPeakG) shockPeakG = accelMagG;
  }

  if (tiltDeg >= TILT_DEG_THRESHOLD) {
    if (!tiltOver) { tiltOver = true; tiltOverSinceMs = now; }
  } else {
    tiltOver = false;
  }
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
    leakHits = 0;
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
    if (++mprFailCount >= 3) {
      mprOk = false;
      leakDetected = false;
      triggeredPad = -1;
      leakHits = 0;
      lastMprRetryMs = now;
      Serial.println(F("[WARN] MPR121 stopped responding - LEAK MONITORING OFF, retrying"));
    }
    return;
  }
  mprFailCount = 0;

  const uint16_t active = mask & leakPadMask;
  if (active) { if (leakHits < 255) leakHits++; }
  else        { leakHits = 0; }

  const bool nowLeak = (leakHits >= LEAK_CONFIRM_READS);
  if (nowLeak) {
    int8_t pad = -1;
    for (uint8_t i = 0; i < 12; i++) {
      if (active & ((uint16_t)1 << i)) { pad = (int8_t)i; break; }
    }
    triggeredPad = pad;
    leakPadSinceSample = pad;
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

// ====================================================================
//  SECTION 7 - BATCHING & PACKET FORMATTER
// ====================================================================

static void accumRange(float v, float &lo, float &hi)
{
  if (isnan(v)) return;
  if (isnan(lo) || v < lo) lo = v;
  if (isnan(hi) || v > hi) hi = v;
}

static void windowLabel(char *dst, size_t n)
{
  const unsigned long sec = BATCH_WINDOW_MS / 1000UL;
  if (sec >= 60UL && (sec % 60UL) == 0UL) snprintf_P(dst, n, PSTR("%luM"), sec / 60UL);
  else                                    snprintf_P(dst, n, PSTR("%luS"), sec);
}

// Summarises everything currently in batch[] into ONE short line:
//   BUOY 1M | T:24.5-24.8C | TDS:182-186ppm | MaxG:1.18 | Tilt:6deg | Leak:NO
// (latest values are shown in the [BATCH] USB line, see flushBatch)
static void buildBatchPacket(char *out, size_t n)
{
  float tMin = NAN, tMax = NAN, dMin = NAN, dMax = NAN;
  float gMax = NAN, tiltMax = NAN;
  bool  leak = false;
  int8_t leakPad = -1;

  for (uint8_t i = 0; i < batchCount; i++) {
    const Sample &s = batch[i];
    accumRange(s.tempC,  tMin, tMax);
    accumRange(s.tdsPpm, dMin, dMax);
    if (!isnan(s.maxG)       && (isnan(gMax)    || s.maxG       > gMax))    gMax    = s.maxG;
    if (!isnan(s.maxTiltDeg) && (isnan(tiltMax) || s.maxTiltDeg > tiltMax)) tiltMax = s.maxTiltDeg;
    if (s.leakPad >= 0) { leak = true; if (leakPad < 0) leakPad = s.leakPad; }
  }
  if (LEAK_LATCH_UNTIL_RESET && leakLatched) {
    leak = true;
    if (leakPad < 0) leakPad = leakLatchedPad;
  }

  char label[8], tSeg[24], dSeg[24], gSeg[10], tiltSeg[12], leakSeg[14];
  windowLabel(label, sizeof(label));
  fmtTempRange(tSeg, sizeof(tSeg), tMin, tMax);
  fmtTdsRange(dSeg, sizeof(dSeg), dMin, dMax);
  fmtFloat(gSeg, sizeof(gSeg), gMax, 2);
  fmtTiltSeg(tiltSeg, sizeof(tiltSeg), tiltMax);
  fmtLeakSeg(leakSeg, sizeof(leakSeg), leak, leakPad, mprOk);

  snprintf_P(out, n, PSTR("BUOY %s | T:%s | TDS:%s | MaxG:%s | Tilt:%s | Leak:%s"),
             label, tSeg, dSeg, gSeg, tiltSeg, leakSeg);
}

// detail = "LEAK P2" / "SHOCK 2.45g" / "TILT 52deg" / "TEST"
//   ALERT LEAK P2 | T:24.8C | TDS:186ppm | G:1.02 | Tilt:5deg | Leak:YES P2
static void buildAlertPacket(char *out, size_t n, const char *detail)
{
  const float t = readTemperatureC();
  const float d = readTdsPpm(t);
  char tSeg[14], dSeg[16], gSeg[10], tiltSeg[12], leakSeg[14];
  fmtTempSeg(tSeg, sizeof(tSeg), t);
  fmtTdsSeg(dSeg, sizeof(dSeg), d);
  fmtFloat(gSeg, sizeof(gSeg), accelMagG, 2);
  fmtTiltSeg(tiltSeg, sizeof(tiltSeg), tiltDeg);
  const bool leak = leakDetected || (LEAK_LATCH_UNTIL_RESET && leakLatched);
  fmtLeakSeg(leakSeg, sizeof(leakSeg), leak, leakDetected ? triggeredPad : leakLatchedPad, mprOk);

  snprintf_P(out, n, PSTR("ALERT %s | T:%s | TDS:%s | G:%s | Tilt:%s | Leak:%s"),
             detail, tSeg, dSeg, gSeg, tiltSeg, leakSeg);
}

// ====================================================================
//  SECTION 8 - SMS QUEUE
// ====================================================================

static void smsDequeue()
{
  if (smsQCount == 0) return;
  smsQHead = (uint8_t)((smsQHead + 1) % SMS_QUEUE_SIZE);
  smsQCount--;
}

// Dry-run: prints what would be sent. Live: queues for the modem.
static bool queueSms(const char *text, bool isAlert)
{
  const size_t len = strlen(text);

  if (!smsLive) {
    Serial.print(F("[DRY-SMS] ("));
    Serial.print(len);
    Serial.print(F(" chars) "));
    Serial.println(text);
    return true;
  }

  uint8_t idx;
  if (smsQCount >= SMS_QUEUE_SIZE) {
    if (!isAlert) {
      Serial.println(F("[WARN] SMS queue full - batch packet dropped"));
      return false;
    }
    // Alert and queue full: overwrite the NEWEST slot (never the head, which may be mid-send).
    idx = (uint8_t)((smsQHead + smsQCount - 1) % SMS_QUEUE_SIZE);
    Serial.println(F("[WARN] SMS queue full - newest queued message replaced by alert"));
  } else {
    idx = (uint8_t)((smsQHead + smsQCount) % SMS_QUEUE_SIZE);
    smsQCount++;
  }
  strncpy(smsQueue[idx].text, text, SMS_MAX_LEN);
  smsQueue[idx].text[SMS_MAX_LEN] = '\0';
  smsQueue[idx].attempts = 0;

  Serial.print(F("[SMS] queued ("));
  Serial.print(len);
  Serial.print(F(" chars, queue="));
  Serial.print(smsQCount);
  Serial.print(F("): "));
  Serial.println(text);
  return true;
}

static void setSmsLive(bool on)
{
  if (on && !phoneLooksValid()) {
    Serial.println(F("[WARN] ALERT_PHONE is still a placeholder - edit it ("));
    return;
  }
  smsLive = on;
  if (!on) { smsQCount = 0; smsQHead = 0; }
  Serial.println(on ? F("[INFO] SMS LIVE - real texts will be sent") : F("[INFO] SMS DRY-RUN - nothing is sent"));
}

// ====================================================================
//  SECTION 9 - SIM800A POWER & SMS  (SoftwareSerial SIM900A, non-blocking)
//
//  Link     : SoftwareSerial SIM900A(10, 11) @ 9600
//             D10 <- modem TXD,  D11 -> modem RXD
//  Sequence : same bytes and delays as the working bench sketch
//               AT+CMGF=1 <CRLF>            then wait 1000 ms
//               AT+CMGS="<phone>" <CRLF>    then wait 1000 ms
//               <message body> <CRLF>       then wait  100 ms
//               CTRL+Z (26)                 then wait 1000 ms  <- power stays ON
//  Modem replies are NOT needed to advance. They are only used to end an
//  attempt early on ERROR / +CMS ERROR and to confirm delivery (+CMGS:).
//  A slow or silent modem is never treated as a dead modem.
//
//  OFF -> BOOT_WAIT -> READY -> CMGF -> CMGS -> BODY -> CTRLZ -> CONFIRM
//      -> READY -> POWERING_DOWN -> OFF
// ====================================================================

// Pins to high-Z when the modem is unpowered, so the Mega cannot back-feed a
// modem whose GND is floating (low-side switching).
static void gsmPinsRelease()
{
  pinMode(GSM_TX_PIN, INPUT);
  pinMode(GSM_RX_PIN, INPUT);
}

static const __FlashStringHelper *modemStateName(uint8_t s)
{
  switch (s) {
    case MS_OFF:           return F("OFF");
    case MS_BOOT_WAIT:     return F("BOOT_WAIT");
    case MS_READY:         return F("READY");
    case MS_SMS_CMGF:      return F("SMS_CMGF");
    case MS_SMS_CMGS:      return F("SMS_CMGS");
    case MS_SMS_BODY:      return F("SMS_BODY");
    case MS_SMS_CTRLZ:     return F("SMS_CTRLZ");
    case MS_SMS_CONFIRM:   return F("SMS_CONFIRM");
    case MS_POWERING_DOWN: return F("POWERING_DOWN");
  }
  return F("?");
}

static void modemSetState(uint8_t s, unsigned long now)
{
  modemState = s;
  modemStateSinceMs = now;
  modemCmdSent = false;
  Serial.print(F("[MDM] state -> "));
  Serial.println(modemStateName(s));
}

static void rxClear()
{
  rxLen = 0;
  rxBuf[0] = '\0';
}

static bool rxHas(const char *needle)
{
  return strstr(rxBuf, needle) != NULL;
}

static void mirrorFlush()
{
  if (mirLen == 0) return;
  mirBuf[mirLen] = '\0';
  Serial.print(F("[RX<] "));
  Serial.println(mirBuf);
  mirLen = 0;
}

// Drains SIM900A into a small rolling buffer, sets the sticky "+CMGS:" / "ERROR"
// flags at the end of each modem line, and mirrors each line to USB.
static void modemPump()
{
  while (SIM900A.available() > 0) {
    const char c = (char)SIM900A.read();
    if (c == '\0') continue;
    modemHeard = true;

    if (rxLen >= RX_BUF_SIZE - 1) {              // keep the most recent half
      const uint8_t keep = RX_BUF_SIZE / 2;
      memmove(rxBuf, rxBuf + (rxLen - keep), keep);
      rxLen = keep;
    }
    rxBuf[rxLen++] = c;
    rxBuf[rxLen] = '\0';

    if (c == '\n') {
      if (rxHas("+CMGS:")) smsSawSent = true;
      if (rxHas("ERROR"))  smsSawError = true;
    }

    if (!MIRROR_MODEM_TO_USB) continue;
    if (c == '\r' || c == '\n') {
      mirrorFlush();
    } else if (c == ' ' && mirLen == 0) {
      // skip leading spaces (the "> " prompt)
    } else {
      if (mirLen < sizeof(mirBuf) - 1) mirBuf[mirLen++] = c;
      if (c == '>' || mirLen >= sizeof(mirBuf) - 1) mirrorFlush();
    }
  }
}

// Power first, THEN open the UART. The MOSFET is never touched again until the
// whole send (including CTRL+Z, the 1000 ms settle and the confirmation wait)
// has finished, or a real failure / power-down happens.
static void modemPowerOn(unsigned long now)
{
  digitalWrite(MOSFET_GATE_PIN, MOSFET_ON_LEVEL);
  SIM900A.begin(MODEM_BAUD);
  rxClear();
  mirLen = 0;
  modemHeard = false;
  smsSawSent = false;
  smsSawError = false;
  smsRetryHoldMs = 0;
  Serial.println(F("[MDM] power ON (MOSFET gate asserted)"));
  modemSetState(MS_BOOT_WAIT, now);
}

static void modemHardOff(unsigned long now, unsigned long holdOffMs)
{
  SIM900A.end();
  gsmPinsRelease();
  digitalWrite(MOSFET_GATE_PIN, MOSFET_OFF_LEVEL);
  rxClear();
  mirLen = 0;
  modemOffSinceMs = now;
  modemOffHoldMs  = holdOffMs;
  Serial.println(F("[MDM] power OFF"));
  modemSetState(MS_OFF, now);
}

static void modemBeginPowerDown(unsigned long now)
{
  rxClear();
  SIM900A.println(F("AT+CPOWD=1"));              // graceful: detaches from the network first
  Serial.println(F("[TX>] AT+CPOWD=1"));
  modemSetState(MS_POWERING_DOWN, now);
}

// Step 1 of the sequence: AT+CMGF=1
static void smsSeqBegin(unsigned long now)
{
  smsSawSent = false;
  smsSawError = false;
  rxClear();
  Serial.print(F("[SMS] sending, attempt "));
  Serial.println(smsQueue[smsQHead].attempts + 1);
  SIM900A.println(F("AT+CMGF=1"));
  Serial.println(F("[TX>] AT+CMGF=1"));
  modemSetState(MS_SMS_CMGF, now);
}

// The modem answered ERROR: retry in the SAME power session after a short pause
// (typical cause: not registered yet). Only the 3rd failure in a row power-cycles it.
static void smsSeqFailed(const __FlashStringHelper *why, unsigned long now)
{
  Serial.print(F("[ERROR] SMS: "));
  Serial.println(why);
  SIM900A.write((uint8_t)27);                      // ESC: cancel a dangling '>' prompt, harmless otherwise

  if (smsQCount > 0) {
    smsQueue[smsQHead].attempts++;
    if (smsQueue[smsQHead].attempts >= SMS_MAX_ATTEMPTS) {
      Serial.println(F("[ERROR] SMS dropped after max attempts"));
      smsDequeue();
    }
  }
  if (modemConsecFails < 255) modemConsecFails++;

  if (modemConsecFails >= 3) {
    const uint8_t over = (uint8_t)(modemConsecFails - 2);
    const uint8_t mult = (over < 4) ? over : 4;
    modemHardOff(now, MODEM_RETRY_DELAY_MS * mult);   // power-cycle + back-off, never gives up for good
  } else {
    smsRetryHoldMs = SMS_RETRY_GAP_MS;
    modemSetState(MS_READY, now);
  }
}

static void modemTick(unsigned long now)
{
  modemPump();

  // Dry-run safety: never leave the modem powered while SMS is not live.
  if (!smsLive) {
    if (modemState != MS_OFF) modemHardOff(now, MODEM_MIN_OFF_MS);
    return;
  }

  // An ERROR during a send ends that attempt immediately.
  if (smsSawError && modemState >= MS_SMS_CMGF && modemState <= MS_SMS_CONFIRM) {
    smsSeqFailed(F("modem answered ERROR / +CMS ERROR (not registered yet? SIM? signal?)"), now);
    return;
  }

  switch (modemState) {

    case MS_OFF: {
      const bool want = (smsQCount > 0) || modemAlwaysOn;
      if (want && (unsigned long)(now - modemOffSinceMs) >= modemOffHoldMs) modemPowerOn(now);
      break;
    }

    case MS_BOOT_WAIT: {                             // fixed wait: boot + network attach
      const unsigned long waited = (unsigned long)(now - modemStateSinceMs);
#if MODEM_SEND_WAKEUP_AT
      if (!modemCmdSent && waited >= (MODEM_BOOT_WAIT_MS - MODEM_WAKE_AT_LEAD_MS)) {
        SIM900A.println(F("AT"));                    // lets a fresh modem lock its baud rate
        Serial.println(F("[TX>] AT (wake-up)"));
        modemCmdSent = true;
      }
#endif
      if (waited >= MODEM_BOOT_WAIT_MS) modemSetState(MS_READY, now);
      break;
    }

    case MS_READY:
      if (smsQCount > 0) {
        if ((unsigned long)(now - modemStateSinceMs) >= smsRetryHoldMs) smsSeqBegin(now);
      } else if (!modemAlwaysOn && (unsigned long)(now - modemStateSinceMs) >= MODEM_LINGER_MS) {
        modemBeginPowerDown(now);
      }
      break;

    case MS_SMS_CMGF:                                // AT+CMGF=1 sent -> wait 1000 ms -> AT+CMGS
      if ((unsigned long)(now - modemStateSinceMs) >= SMS_STEP1_WAIT_MS) {
        SIM900A.print(F("AT+CMGS=\""));
        SIM900A.print(ALERT_PHONE);
        SIM900A.println('"');
        Serial.print(F("[TX>] AT+CMGS=\""));
        Serial.print(ALERT_PHONE);
        Serial.println('"');
        modemSetState(MS_SMS_CMGS, now);
      }
      break;

    case MS_SMS_CMGS:                                // AT+CMGS sent -> wait 1000 ms -> body
      if ((unsigned long)(now - modemStateSinceMs) >= SMS_STEP2_WAIT_MS) {
        smsTxIndex = 0;
        smsBodyDone = false;
        modemSetState(MS_SMS_BODY, now);
      }
      break;

    case MS_SMS_BODY: {                              // body + CRLF, wait 100 ms, then CTRL+Z
      const char *txt = smsQueue[smsQHead].text;
      const uint8_t len = (uint8_t)strlen(txt);
      if (smsTxIndex < len) {
        uint8_t n = 0;                               // a few bytes per pass keeps loop() responsive
        while (smsTxIndex < len && n < GSM_TX_CHUNK) {
          SIM900A.write((uint8_t)txt[smsTxIndex++]);
          n++;
        }
      } else if (!smsBodyDone) {
        SIM900A.println();                           // same line end println(body) would add
        smsBodyDone = true;
        smsBodyDoneMs = now;
        Serial.print(F("[TX>] <message body, "));
        Serial.print(len);
        Serial.println(F(" chars>"));
      } else if ((unsigned long)(now - smsBodyDoneMs) >= SMS_STEP3_WAIT_MS) {
        SIM900A.write((uint8_t)26);                  // CTRL+Z
        Serial.println(F("[TX>] CTRL+Z"));
        modemSetState(MS_SMS_CTRLZ, now);
      }
      break;
    }

    case MS_SMS_CTRLZ:                               // 1000 ms settle, modem power stays ON
      if ((unsigned long)(now - modemStateSinceMs) >= SMS_STEP4_WAIT_MS) {
        modemSetState(MS_SMS_CONFIRM, now);
      }
      break;

    case MS_SMS_CONFIRM: {                           // slow reply = fine, never a hard failure
      const unsigned long waited = (unsigned long)(now - modemStateSinceMs);
      if (smsSawSent) {
        Serial.println(F("[SMS] sent OK (modem confirmed)"));
        smsDequeue();
        modemConsecFails = 0;
        smsRetryHoldMs = 0;
        modemSetState(MS_READY, now);
      } else if (waited >= SMS_CONFIRM_WAIT_MS) {
        Serial.println(modemHeard
          ? F("[SMS] no +CMGS confirmation yet - assuming it was sent (UNCONFIRMED)")
          : F("[SMS] modem never replied on D10 - assuming sent (UNCONFIRMED). Check modem TXD -> D10 wiring."));
        smsDequeue();
        modemConsecFails = 0;
        smsRetryHoldMs = 0;
        modemSetState(MS_READY, now);
      }
      break;
    }

    case MS_POWERING_DOWN: {
      const unsigned long waited = (unsigned long)(now - modemStateSinceMs);
      if (waited >= MODEM_POWERDOWN_WAIT_MS || (rxHas("POWER DOWN") && waited >= 1500UL)) {
        modemHardOff(now, MODEM_MIN_OFF_MS);
      }
      break;
    }
  }
}
// ====================================================================
//  SECTION 10 - ALERTS
// ====================================================================

static bool alertCooldownOk(uint8_t type, unsigned long now)
{
  return !alertSentOnce[type] || (unsigned long)(now - lastAlertMs[type]) >= ALERT_COOLDOWN_MS;
}

static bool alertBudgetOk(unsigned long now)
{
  if ((unsigned long)(now - alertHourStartMs) >= 3600000UL) {
    alertHourStartMs = now;
    alertsThisHour = 0;
    alertBudgetWarned = false;
  }
  return alertsThisHour < MAX_ALERT_SMS_PER_HOUR;
}

static void sendAlert(uint8_t type, const char *detail, unsigned long now)
{
  alertSentOnce[type] = true;          // start the cooldown even if the budget blocks the SMS
  lastAlertMs[type] = now;

  if (!alertBudgetOk(now)) {
    if (!alertBudgetWarned) {
      alertBudgetWarned = true;
      Serial.println(F("[WARN] hourly alert SMS cap reached - alerts suppressed (buzzer still sounds)"));
    }
    buzzerStart(2, 150, 100);
    return;
  }
  alertsThisHour++;

  switch (type) {
    case ALERT_LEAK:  buzzerStart(3, 200, 120); break;
    case ALERT_SHOCK: buzzerStart(1, 700, 0);   break;
    default:          buzzerStart(2, 300, 150); break;
  }

  char pkt[SMS_MAX_LEN + 1];
  buildAlertPacket(pkt, sizeof(pkt), detail);
  Serial.print(F("[ALERT] "));
  Serial.println(pkt);
  queueSms(pkt, true);
}

static void evaluateAlerts(unsigned long now)
{
  char detail[24];

  // Leak: level condition, repeats only after the cooldown.
  if (leakDetected && alertCooldownOk(ALERT_LEAK, now)) {
    if (triggeredPad >= 0) snprintf_P(detail, sizeof(detail), PSTR("LEAK P%d"), (int)triggeredPad);
    else                   copyStr(detail, sizeof(detail), "LEAK");
    sendAlert(ALERT_LEAK, detail, now);
  }

  // Shock: one-shot event flagged by the 50 Hz IMU poll.
  if (shockPending) {
    if (alertCooldownOk(ALERT_SHOCK, now)) {
      char g[10];
      fmtFloat(g, sizeof(g), shockPeakG, 2);
      snprintf_P(detail, sizeof(detail), PSTR("SHOCK %sg"), g);
      sendAlert(ALERT_SHOCK, detail, now);
    }
    shockPending = false;
    shockPeakG = 0.0f;
  }

  // Tilt: must persist for TILT_HOLD_MS so a single wave does not trigger it.
  if (tiltOver && (unsigned long)(now - tiltOverSinceMs) >= TILT_HOLD_MS &&
      alertCooldownOk(ALERT_TILT, now)) {
    snprintf_P(detail, sizeof(detail), PSTR("TILT %ddeg"), (int)lround(tiltDeg));
    sendAlert(ALERT_TILT, detail, now);
  }
}

// ====================================================================
//  SECTION 11 - SAMPLING & BATCH WINDOW
// ====================================================================

static void takeSample(unsigned long now)
{
  lastSampleMs = now;
  const float t = readTemperatureC();
  const float d = readTdsPpm(t);

  if (batchCount < BATCH_MAX_SAMPLES) {
    Sample &s = batch[batchCount++];
    s.tempC      = t;
    s.tdsPpm     = d;
    s.maxG       = peakGSinceSample;
    s.maxTiltDeg = peakTiltSinceSample;
    s.leakPad    = (leakDetected && triggeredPad >= 0) ? triggeredPad : leakPadSinceSample;
  } else {
    Serial.println(F("[WARN] batch buffer full - sample skipped"));
  }
  peakGSinceSample = NAN;
  peakTiltSinceSample = NAN;
  leakPadSinceSample = -1;

  Serial.print(F("[SAMPLE "));
  Serial.print(batchCount);
  Serial.print('/');
  Serial.print((unsigned)(BATCH_WINDOW_MS / SAMPLE_INTERVAL_MS));
  Serial.print(F("] T="));
  printFloatOrNA(t, 1);
  Serial.print(F("C TDS="));
  printFloatOrNA(d, 0);
  Serial.println(F("ppm"));
}

static void flushBatch(unsigned long now)
{
  batchWindowStartMs += BATCH_WINDOW_MS;
  if ((unsigned long)(now - batchWindowStartMs) >= BATCH_WINDOW_MS) batchWindowStartMs = now;

  if (batchCount == 0) {
    Serial.println(F("[WARN] window ended with no samples"));
    return;
  }

  char pkt[SMS_MAX_LEN + 1];
  buildBatchPacket(pkt, sizeof(pkt));

  const Sample &last = batch[batchCount - 1];
  Serial.print(F("[BATCH] "));
  Serial.print(batchCount);
  Serial.print(F(" samples, latest T="));
  printFloatOrNA(last.tempC, 1);
  Serial.print(F("C TDS="));
  printFloatOrNA(last.tdsPpm, 0);
  Serial.println(F("ppm"));

  queueSms(pkt, false);
  batchCount = 0;
}

static void tickBatching(unsigned long now)
{
  if ((unsigned long)(now - lastSampleMs) >= SAMPLE_INTERVAL_MS) takeSample(now);
  if ((unsigned long)(now - batchWindowStartMs) >= BATCH_WINDOW_MS) flushBatch(now);
}

// ====================================================================
//  SECTION 12 - USB DIAGNOSTICS
// ====================================================================

static void printHelp()
{
  Serial.println(F("---- USB commands ----"));
  Serial.println(F(" h  this help"));
  Serial.println(F(" s  full status"));
  Serial.println(F(" d  MPR121 pad diagnostics (baseline / filtered / delta)"));
  Serial.println(F(" p  preview the batch packet from the samples so far"));
  Serial.println(F(" t  send a test SMS through the normal path (dry-run unless live)"));
  Serial.println(F(" l  toggle SMS live / dry-run"));
  Serial.println(F(" o  toggle modem always-on / power-gated"));
  Serial.println(F(" c  toggle your 1 Hz water-quality CSV"));
  Serial.println(F(" b  beep test"));
  Serial.println(F(" r  clear the latched leak flag"));
}

static void printStatus()
{
  const unsigned long now = millis();
  const float t = readTemperatureC();
  const float d = readTdsPpm(t);

  Serial.println(F("---------------- STATUS ----------------"));
  Serial.print(F("Uptime        : ")); Serial.print(now / 1000UL); Serial.println(F(" s"));
  Serial.print(F("Mode          : "));
  Serial.println(OPERATING_MODE == EXHIBITION_FAST_MODE ? F("EXHIBITION_FAST") : F("BATCH_60S"));
  Serial.print(F("Sample/window : ")); Serial.print(SAMPLE_INTERVAL_MS / 1000UL);
  Serial.print(F(" s / ")); Serial.print(BATCH_WINDOW_MS / 1000UL); Serial.println(F(" s"));
  Serial.print(F("Batch         : ")); Serial.print(batchCount); Serial.println(F(" samples held"));
  Serial.print(F("Temperature   : ")); printFloatOrNA(t, 2); Serial.print(F(" C  (probe "));
  Serial.print(tempSensorReady ? F("ok") : F("MISSING"));
  Serial.print(F(", worst read ")); Serial.print(maxTempReadBlockMs); Serial.println(F(" ms)"));
  Serial.print(F("TDS           : ")); printFloatOrNA(d, 1);
  Serial.print(F(" ppm  (ADC ")); Serial.print(rawADC);
  Serial.print(F(", ")); Serial.print(signalVoltage, 3); Serial.println(F(" V)"));
  Serial.print(F("IMU           : ")); Serial.print(mpuOk ? F("ok") : F("OFFLINE"));
  Serial.print(F("  |a|=")); printFloatOrNA(accelMagG, 2);
  Serial.print(F(" g  tilt=")); printFloatOrNA(tiltDeg, 1); Serial.println(F(" deg"));
  Serial.print(F("Leak (MPR121) : ")); Serial.print(mprOk ? F("ok") : F("OFFLINE"));
  Serial.print(F("  now=")); Serial.print(leakDetected ? F("YES") : F("no"));
  Serial.print(F("  latched=")); Serial.println(leakLatched ? F("YES") : F("no"));
  Serial.print(F("SMS           : ")); Serial.print(smsLive ? F("LIVE") : F("DRY-RUN"));
  Serial.print(F("  phone ")); Serial.print(phoneLooksValid() ? F("set") : F("PLACEHOLDER"));
  Serial.print(F("  queue=")); Serial.println(smsQCount);
  Serial.print(F("Modem         : ")); Serial.print(modemStateName(modemState));
  Serial.print(modemAlwaysOn ? F("  (always-on)") : F("  (power-gated)"));
  Serial.print(F("  fails=")); Serial.println(modemConsecFails);
  Serial.print(F("Alerts/hour   : ")); Serial.print(alertsThisHour);
  Serial.print('/'); Serial.println(MAX_ALERT_SMS_PER_HOUR);
  Serial.print(F("Free RAM      : ")); Serial.print(freeRam()); Serial.println(F(" bytes"));
  Serial.println(F("----------------------------------------"));
}

static void printLiveStatus(unsigned long now)
{
  if (STATUS_PRINT_MS == 0) return;
  if ((unsigned long)(now - lastStatusMs) < STATUS_PRINT_MS) return;
  lastStatusMs = now;

  const float t = readTemperatureC();
  const float d = readTdsPpm(t);
  Serial.print(F("[LIVE] T="));    printFloatOrNA(t, 1);
  Serial.print(F("C TDS="));       printFloatOrNA(d, 0);
  Serial.print(F("ppm G="));       printFloatOrNA(accelMagG, 2);
  Serial.print(F(" Tilt="));       printFloatOrNA(tiltDeg, 0);
  Serial.print(F(" Leak="));
  if (!mprOk)            Serial.print(F("NA"));
  else if (leakDetected) { Serial.print(F("YES P")); Serial.print((int)triggeredPad); }
  else                   Serial.print(leakLatched ? F("latched") : F("no"));
  Serial.print(F(" | IMU=")); Serial.print(mpuOk ? F("ok") : F("OFF"));
  Serial.print(F(" MPR="));   Serial.print(mprOk ? F("ok") : F("OFF"));
  Serial.print(F(" SMS="));   Serial.print(smsLive ? F("LIVE") : F("DRY"));
  Serial.print(F(" modem=")); Serial.print(modemStateName(modemState));
  Serial.print(F(" q="));     Serial.println(smsQCount);
}

static void handleUsbCommands()
{
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    switch (c) {
      case 'h': case '?':
        printHelp();
        break;
      case 's':
        printStatus();
        break;
      case 'd':
        printMprDiag();
        break;
      case 'p': {
        if (batchCount == 0) { Serial.println(F("[INFO] no samples yet")); break; }
        char pkt[SMS_MAX_LEN + 1];
        buildBatchPacket(pkt, sizeof(pkt));
        Serial.print(F("[PREVIEW] ("));
        Serial.print(strlen(pkt));
        Serial.print(F(" chars) "));
        Serial.println(pkt);
        break;
      }
      case 't': {
        char pkt[SMS_MAX_LEN + 1];
        buildAlertPacket(pkt, sizeof(pkt), "TEST");
        queueSms(pkt, false);
        break;
      }
      case 'l':
        setSmsLive(!smsLive);
        break;
      case 'o':
        modemAlwaysOn = !modemAlwaysOn;
        Serial.println(modemAlwaysOn ? F("[INFO] modem ALWAYS-ON") : F("[INFO] modem POWER-GATED"));
        break;
      case 'c':
        wqCsvEnabled = !wqCsvEnabled;
        if (wqCsvEnabled) Serial.println(F("UPTIME_MS,TEMP_C,TDS_ADC,VOLTAGE_V,TDS_25_PPM,STATUS"));
        else              Serial.println(F("[INFO] CSV off"));
        break;
      case 'b':
        buzzerStart(2, 150, 100);
        break;
      case 'r':
        leakLatched = false;
        leakLatchedPad = -1;
        Serial.println(F("[INFO] leak latch cleared"));
        break;
      default:
        break;      // ignore CR / LF / anything else
    }
  }
}

// ====================================================================
//  SECTION 13 - setup() and loop()
// ====================================================================

void setup()
{
  // Modem and buzzer OFF before anything else.
  pinMode(MOSFET_GATE_PIN, OUTPUT);
  digitalWrite(MOSFET_GATE_PIN, MOSFET_OFF_LEVEL);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, BUZZER_OFF_LEVEL);
  gsmPinsRelease();                        // D10/D11 high-Z until the modem is powered

  Serial.begin(115200);
  Serial.println();
  Serial.println(F("======================================"));
  Serial.println(F(" AERONYX DRIFT BUOY - TELEMETRY"));
  Serial.println(F("======================================"));
  Serial.print(F("Mode: "));
  Serial.println(OPERATING_MODE == EXHIBITION_FAST_MODE ? F("EXHIBITION_FAST") : F("BATCH_60S"));

  if (smsLive && !phoneLooksValid()) {
    Serial.println(F("[WARN] SMS_LIVE_DEFAULT is 1 but ALERT_PHONE is a placeholder - staying in DRY-RUN"));
    smsLive = false;
  }
  Serial.println(smsLive ? F("[INFO] SMS LIVE") : F("[INFO] SMS DRY-RUN (type l to go live, h for help)"));

  wqBegin();

  Wire.begin();
  Wire.setClock(100000UL);                 // 100 kHz: safer with long MPR121 wires
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000UL, true);      // a stuck bus can never hang loop()
#endif
#if DISABLE_MEGA_I2C_PULLUPS
  digitalWrite(SDA, LOW);
  digitalWrite(SCL, LOW);
#endif

  buildLeakMask();

  mpuOk = mpuInit();
  if (!mpuOk) Serial.println(F("[WARN] MPU6050 not found on 0x68/0x69 - continuing without shock/tilt"));
  mprOk = mprInit();
  if (!mprOk) Serial.println(F("[WARN] MPR121 not found on 0x5A-0x5D - continuing WITHOUT leak monitoring"));

  const unsigned long now = millis();
  lastSampleMs       = now;
  batchWindowStartMs = now;
  lastImuPollMs      = now;
  lastLeakPollMs     = now;
  lastStatusMs       = now;
  alertHourStartMs   = now;
  lastMpuRetryMs     = now;
  lastMprRetryMs     = now;
  lastWqRetryMs      = now;

  buzzerStart(1, 80, 0);                   // boot chirp
  Serial.println(F("[INFO] running"));
}

void loop()
{
  unsigned long now = millis();

  handleUsbCommands();

  tickWaterQuality(now);          // your samplers (non-blocking)
  now = millis();

  pollImu(now);                   // 50 Hz
  pollLeak(now);                  // 10 Hz
  evaluateAlerts(now);            // leak / shock / tilt -> buzzer + SMS (with cooldown)
  buzzerTick(now);

  tickBatching(now);              // sample + 60 s summary
  modemTick(now);                 // SIM800A power + SMS state machine

  if (wqCsvEnabled) { calculateTDS(); broadcastData(); }
  printLiveStatus(now);
}