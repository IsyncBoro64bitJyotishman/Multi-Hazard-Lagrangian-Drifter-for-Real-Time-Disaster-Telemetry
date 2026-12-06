# Aquadrifter Lagrangian drifter buoy v1.1

Apply these modules to the attached **1,844-line** v1 source on an Arduino Mega 2560. The integration preserves the v1 ADC reference, 31-sample median, 40 ms TDS sampling interval, temperature bounds, TDS polynomial, and compensation constants. The original 1 Hz USB water-quality CSV remains available with `c`. The DS18B20 conversion now runs between loop passes, with a scratchpad CRC check and the original °C scaling. Use the probe in three-wire, externally powered mode.

## 1. Pin and interface map

| Module | Mega 2560 connection | Power and logic |
|---|---|---|
| **Existing TDS board** | **A1** analog input | Keep the original ADC reference and sensor supply. Check that the analog output stays in the Mega ADC range. |
| **Existing DS18B20** | **D9** 1-Wire data | Keep D9. For a bare, three-wire 5 V probe, use a 4.7 kΩ data-to-5 V pull-up as a starting point. Verify the breakout and wiring first. |
| **Existing buzzer** | **D8**, active high | Keep the existing driver and supply. Use a transistor driver if the buzzer exceeds the GPIO rating. |
| **Turbidity** | **A0** analog input | Power the interface board as specified. Confirm its output is within 0–5 V at A0. This build reports ADC counts. |
| **GPS** | Hardware Serial1, GPS TX → Mega RX1 **D19**. Optional Mega TX1 **D18** → GPS RX | Default 9,600 baud. Use the breakout's rated supply and UART logic. Level-shift D18 if GPS RX is 3.3 V. One-way NMEA only needs RX1 and common ground. |
| **SX1268 raw SPI** | **D49** NSS, **D2** DIO1, **D48** NRST, **D47** BUSY. Shared **D50** MISO, **D51** MOSI, **D52** SCK, or equivalent ICSP SPI pins | Use a dedicated, regulated 3.3 V supply for a 3.3 V module. Translate Mega outputs SCK/MOSI/NSS/NRST down to 3.3 V. Use a compatible receiver or up-translator for MISO/DIO1/BUSY. Follow the exact carrier schematic for oscillator and RF switching. A UART-only modem board requires a different driver. |
| **MicroSD over SPI** | **D53** CS, **D50** MISO, **D51** MOSI, **D52** SCK | A bare card needs 3.3 V power and signaling. Use a Mega-compatible breakout or SPI level shifting. Verify its MISO output is high impedance with CS high. Keep D53 configured as output. |
| **DS3231** | **D20** SDA, **D21** SCL, fixed **0x68** | Use a compatible breakout and battery. Check the module's charging circuitry before fitting a coin cell. |
| **Existing MPU6050** | D20/D21, **0x69** with **AD0 high** | Tie AD0 to the MPU breakout's logic rail, normally 3.3 V. If you previously used 0x68, move AD0 before connecting the RTC. |
| **BME280** | **D20/D21**, 0x76 or 0x77 | Bare sensor and logic are 3.3 V class. Use a translated I²C bus or a breakout with built-in translation. |
| **GY-271** | **D20/D21**, QMC5883L 0x0D or HMC5883L 0x1E | Verify the chip and the breakout logic voltage. Mount it away from magnets, battery leads, buzzer and radio current loops. |
| **Existing MPR121 leak pads** | **D20/D21**, 0x5A–0x5D. Keep ELE0–2 if those are your wired pads. | Bare chip is 3.3 V class. Put it on the low-voltage side of the I²C translator. Keep the original 12/6 touch and release settings as the starting calibration. |
| **White LED MOSFET** | **D7** gate, repurposed from the old modem. D10 and D11 are freed. | Disconnect the GSM circuit from D7 first. For a small indicator, wire +5 V → 330 Ω series resistor → LED anode, LED cathode → drain, source → common GND. Use a logic-level N-MOSFET with about 100–220 Ω at the gate and a 10 kΩ gate-to-GND pull-down. Use the LED module's rated driver for a high-power lamp. |

Use a bidirectional I²C translator between the 5 V Mega and raw 3.3 V sensors, with pull-ups on each side. Check whether each breakout already provides pull-ups. An onboard regulator alone does not establish 5 V I/O tolerance. Connect grounds, put decoupling close to the radio and SD, and keep their return currents out of the analog probe ground path. Size the 3.3 V supply for the measured burst load of the installed hardware. [Arduino Mega 2560](https://docs.arduino.cc/hardware/mega-2560/) · [Bosch BME280 data sheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bme280-ds002.pdf) · [NXP MPR121 data sheet](https://www.nxp.jp/docs/en/data-sheet/MPR121.pdf)

## 2. Apply the drop-in patch

1. Extract the ZIP, leaving all headers beside `apply_v1_1.py`. Save your original sketch or use the attached text exactly as provided.
2. Run the command below from the extracted folder. Python 3 creates a separate Arduino sketch directory. The patch checks the v1 source against the attachment, allowing newline-style changes.
3. In Arduino IDE, open `Aeronyx_v1_1/Aeronyx_v1_1.ino`, select **Arduino Mega or Mega 2560**, and verify the sketch before uploading. Keep the original sketch for the side-by-side calibration test.

```sh
python3 apply_v1_1.py "path/to/Pasted text(1).txt" Aeronyx_v1_1
```

Install these versions via Boards Manager and Library Manager. The radio module is written against **RadioLib 8.0.0**, whose config fields take integer Hz.

| Package | Verified build version |
|---|---|
| Arduino AVR Boards | 1.8.8 |
| RadioLib | 8.0.0 |
| TinyGPSPlus | 1.0.3 |
| SdFat | 2.3.0 |
| BME280 by Tyler Glenn | 3.0.0 |
| OneWire | 2.3.8 |
| RTClib | 2.1.4 |
| Adafruit MPR121 | 1.2.1 |
| Adafruit BusIO | 1.17.4 |

The standard IDE build uses **4,686 bytes of global SRAM**, leaving 3,506 bytes before stack and any library heap use. Firmware samples and frames use fixed buffers. With Arduino CLI, the following verified build uses RadioLib's static buffer mode and a 256-byte receive ring for the hardware UARTs. The larger ring helps absorb brief SD stalls. This build uses 5,070 bytes of global SRAM and leaves 3,122 bytes before stack and heap use.

```sh
arduino-cli compile --fqbn arduino:avr:mega:cpu=atmega2560 \
  --build-property "compiler.cpp.extra_flags=-DRADIOLIB_STATIC_ONLY=1 -DSERIAL_RX_BUFFER_SIZE=256" \
  Aeronyx_v1_1
```

### Exact GSM and SMS removals

Line numbers refer to the original attachment. Edit from bottom to top if applying by line number. The “Manual replacements” appendix contains the literal edits used by the installer.

| Original lines | Remove or replace |
|---|---|
| 1–25, 28, 30 | Replace the modem-era intro and `#include <SoftwareSerial.h>`. Remove `#include <7semi_DS18B20.h>` for the asynchronous OneWire path. |
| 39–119, 148–151, 156–192 | Remove the GSM operating modes, old batching constants, modem MOSFET state/polarity, SMS destination/queue/baud/timeouts, `GSM_RX_PIN`, `GSM_TX_PIN`, `SIM900A`, SMS alert limits and modem wiring notes. Reintroduce the original D8 active buzzer. The MPR121 macro uses current library spelling. |
| 198–220, 250–259, 266–292 | Remove the v1 `Sample` / `batch` state, `SmsMsg`, `smsQueue`, `smsQHead`, `smsQCount`, `smsLive`, SMS alert state and `ModemState` with its RX, retry and timing globals. |
| 674–769 | Remove old packet formatting helpers and `phoneLooksValid()`. |
| 1045–1844 | Remove all GSM/SMS, old batch, alert and USB dispatch code below `buzzerTick()`. Put `#include "v1_1_hooks.h"` there. This inserts the exact replacement `setup()` and `loop()` from the included header. |

That last cut removes `accumRange`, `windowLabel`, `buildBatchPacket`, `buildAlertPacket`, `smsDequeue`, `queueSms`, `setSmsLive`, `gsmPinsRelease`, `modemStateName`, `modemSetState`, `rxClear`, `rxHas`, `mirrorFlush`, `modemPump`, `modemPowerOn`, `modemHardOff`, `modemBeginPowerDown`, `smsSeqBegin`, `smsSeqFailed`, `modemTick`, `alertCooldownOk`, `alertBudgetOk`, `sendAlert`, `evaluateAlerts`, `takeSample`, `flushBatch`, `tickBatching`, `printHelp`, `printStatus`, `printLiveStatus`, and the old `handleUsbCommands`. The replacement `setup()` drops `gsmPinsRelease()` and SMS checks. The replacement `loop()` drops `evaluateAlerts()`, `tickBatching()`, and `modemTick()`. USB now offers `h`, `s`, `d`, `r`, `c`, and `b`.

### File layout and cadence

| File | Responsibility |
|---|---|
| `gps_tracker.h` | Bounded NMEA draining, checksummed RMC/GGA from GP and GN talkers, 3 s expiry, satellite count and speed in m/s and km/h |
| `lora_telemetry.h` | RF config, fixed-buffer packet encoder, asynchronous TX, radio and host TX deadlines, 15 s error retry and airtime guard |
| `mosfet_led.h` | Active-high gate, 100 ms pulse every 3 s while the radio is online, low when it is offline |
| `hazard_engine.h` | TDS/turbidity conditioning for alerts, IMU event checks, pressure trend and hazard priority |
| `field_sensors.h` | Asynchronous DS18B20 conversion, BME280 checked I²C with library compensation, GY-271 drivers and magnetic heading |
| `rtc_clock_adapter.h` | DS3231 validity checks, monotonic uptime in seconds, wear-leveled boot ID |
| `sd_blackbox.h` | Searchable CSV history, four-sample RAM queue, card retry, flush and row recovery |
| `v1_1_hooks.h` | Mega pin config and complete replacement `setup()` / `loop()`, V1 sensor and buzzer hooks |

Each periodic sample and each new confirmed leak is queued for SD independently of GPS and the receiver. The loop avoids SD operations during local radio TX and leaves 75 ms between radio and SD power operations. A confirmed leak gets a local buzzer alarm and the next eligible LoRa slot, subject to the active packet, airtime guard and any radio fault. The LED indicates that the transmitter is ready/operating, so it keeps its cadence even with missing secondary sensors or while waiting for the next packet.

SD operations and short driver transactions can still occupy the CPU. A slow card or retry can introduce LED jitter, delay a 50 Hz motion poll, or fill the GPS UART buffer. Measure this on your hardware. The logger syncs each row. A missing card or prolonged stall can overflow the four-row queue, which drops the oldest pending row and increments `sd_lost`. Power loss can still lose an in-flight row or damage a card. A device holding SDA/SCL low can interrupt the entire I²C bus. Wire's timeout lets the rest of the buoy keep running.

Use a **FAT16/FAT32** card. Each boot opens a file such as `B000002A.CSV` for boot 42. EEPROM bytes **0–191** hold the rotating boot IDs. The RTC must be set to **UTC** using a one-time DS3231 sketch (e.g. RTClib's DS3231 example with the correct UTC time and `adjust()`). When the RTC is missing, returns an invalid date, or reports oscillator stop, `utc_unix` is `-` and the row remains identifiable by boot ID, sample ID and uptime. [DS3231 data sheet](https://www.analog.com/media/en/technical-documentation/data-sheets/ds3231.pdf)

## 3. Packet, hazard and tuning reference

Default RF settings are **433.920 MHz**, **SF7**, **125 kHz**, **4/5**, **+5 dBm conducted**, sync word **0x12**, eight-symbol preamble, explicit header, CRC enabled and standard IQ. No RF settings were present in the GSM v1. Set the parameters in `RadioSettings` to match the shore receiver. `VoltageNone` selects a crystal. Use the carrier's specified DIO3 TCXO voltage when fitted. For a module requiring external TXEN/RXEN control, follow its schematic and adapt the RF-switch control before transmitting. Under India's cited 2022 433 MHz rules, the first category specifies 433.05–434.79 MHz, 10 mW ERP and a duty cycle of at most 10%. Verify the installed antenna ERP and applicable equipment requirements. The firmware spaces attempts using the SX1268 hardware TX time budget. [RadioLib SX1268 API](https://jgromes.github.io/RadioLib/class_s_x1268.html) · [India Department of Telecommunications gazette](https://www.eservices.dot.gov.in/sites/default/files/circular-notifications/the-use-of-low-power-radio-frequency-devices-in-the-frequency-band-433.05-to-434.79-mhz-exemption-from-license-rules-2022.pdf)

```text
B11,14,42,39,1796300130,190,1,26.144516,91.736237,152,9,2340,4126,352,10058,860,2610,325,84,-27,38,1320,1163,0,-,4,000B,0000,0
```

One LoRa payload is one ASCII CSV row with **29 fields**, including `B11` and the TX sequence. There is no terminating newline in the radio frame. The SD file adds a newline and uses the same row format starting at `boot`. `-` means unavailable. The example reports **1.52 m/s**, **23.40 °C water**, **412.6 ppm TDS**, and **1005.8 hPa**. Code 4 is `FLOOD_SURGE`. Flags `000B` indicate concurrent storm, turbidity and flood cues.

| LoRa column(s) | Meaning |
|---|---|
| 1–4 | Schema `B11`, TX attempt sequence, EEPROM boot ID, sample sequence. Compare `(boot, tx)` for gaps and `(boot, sample)` when joining to SD. |
| 5–7 | UTC Unix seconds or `-`, uptime seconds, fix 0/1 |
| 8–11 | Latitude and longitude in signed decimal degrees, speed in cm/s, satellites used. Divide speed by 100 for m/s or multiply by 0.036 for km/h. |
| 12–18 | Water °C ×100, v1 compensated TDS ppm ×10, turbidity ADC count, pressure hPa ×10, RH % ×10, air °C ×100, positive pressure drop in hPa/h ×100 |
| 19–25 | Tilt, roll and pitch in degrees ×10, peak acceleration in mg, magnetic heading in degrees ×10, confirmed leak 0/1, first active or latched MPR121 pad index |
| 26–29 | Primary hazard code, hazard bitmask in hex, sample-time health bitmask in hex, total SD samples dropped this boot |

The stream is one-way LoRa. `TX complete` on the USB status means the buoy radio completed a transmission. Compare counters with the shore receiver to measure delivery. A recent sample can be sent again when the TX schedule is faster than the SD sampling schedule.

| Code | Primary hazard | Evaluation |
|---|---|---|
| 0 | `NORMAL` | No alert rule active. Check the health mask for data gaps. |
| 1 | `PRE_STORM` | Falling pressure over the configured trend window plus high RH |
| 2 | `TURBIDITY_SURGE` | Conditioned turbidity exceeds the local threshold for three samples |
| 3 | `CONTAMINATION_ALERT` | Conditioned TDS estimate exceeds its local threshold for three samples |
| 4 | `FLOOD_SURGE` | Conditioned turbidity is high and fresh GPS drift speed exceeds its local threshold for three samples |
| 5 | `HULL_LEAK` | Same configured pad active for two consecutive polls by default. Latched at the buoy until dry and cleared or rebooted |

Hazard flags, least-significant bit first, are **storm, turbidity, TDS, flood, hull leak, shock, sustained tilt**. The table's primary codes are ordered by increasing priority. Shock and sustained tilt are motion flags. `peak_mg` retains the maximum valid accelerometer magnitude even if a brief bump fails the alert confirmation. Roll, pitch and heading use a filtered gravity vector when acceleration is near 1 g. Heading is magnetic. Calibrate `offset` and `scale` in `Compass::tick()` with a slow 3D rotation of the assembled buoy. Align both sensors to X bow, Y port, Z up, remap axes as needed, and test against a known magnetic bearing with the radio and buzzer powered. Compare GPS drift and compass bearing as different measurements.

Health bits, least-significant bit first, are **water temperature, TDS, turbidity, BME280, MPU6050, compass, MPR121, no GPS fix, RTC uptime fallback, SD unavailable, LoRa unavailable, boot ID write failure**. A set bit flags a data gap or degraded subsystem. Missing sensor values are marked `-`. The TDS health bit can also flag a saturated ADC while preserving the v1 TDS value for review.

| Setting | Initial value | Field tuning |
|---|---|---|
| `P_DROP_THRESHOLD` | 3.0 hPa/hour over about 10 minutes | Compare with local station and fair-weather records. Set `STORM_HUMIDITY_THRESHOLD` (80% RH) and check the enclosure exposes the BME280 to ambient air through a suitable vent. |
| `TURBIDITY_THRESHOLD` | 400 raw ADC counts, with lower values meaning cloudier water by default | Measure clear water and controlled sediment samples using the installed probe. Change the comparison direction with `TURBIDITY_RISES_WITH_CLOUDINESS` if needed. |
| `TDS_THRESHOLD` | 750 estimated ppm | Tune from representative site baselines and reference solutions. The TDS alert estimates a change in dissolved ions and needs follow-up sampling to identify its cause. The v1 TDS values written to SD and radio retain the original compensation. |
| `SPEED_THRESHOLD` | 1.4 m/s | Compare normal drift in calm and fast water at your site. Tune the combined speed/turbidity rule using known flows. |
| `TX_INTERVAL_MS` | 15,000 ms | Increase for battery life or higher airtime. The radio guard can lengthen the interval for slow RF presets. |
| `SD_LOG_INTERVAL_MS` | 5,000 ms | Decrease for higher time resolution after measuring SD latency and queue drops. Longer logging intervals also increase the time covered by three consecutive wet-condition samples. |
| `LED_BLINK_INTERVAL_MS` / `LED_PULSE_MS` | 3,000 / 100 ms | Confirm the timing on the MOSFET gate. Tune pulse width for visibility with your actual LED and resistor. |

## 4. Bench validation before deployment

1. **Boot and pin checks.** Power down before changing the wiring. Confirm A1/D9/D8, D7 gate idle low, and I²C devices at their expected addresses, especially MPU at 0x69 and DS3231 at 0x68. Check both SPI CS lines idle high and MISO releases when each device is deselected.
2. **RTC and SD.** With a FAT32 card inserted, boot with the receiver off and GPS indoors. Look for a CSV header, sequential samples, a UTC timestamp and no-fix fields. Boot with RTC unplugged or oscillator stop set. Expect `-` UTC, a new boot ID and increasing uptime. Boot with SD absent and check via USB `s` that LoRa still runs and the drop counter eventually increments. Restore the card and inspect logging across a controlled power interruption.
3. **TDS and turbidity.** Toggle USB `c` and compare v1/v1.1 in the same reference solution at two stable temperatures, with the same probe, analog board and supply. At the same temperature and median ADC value, compare `TDS_25_PPM` directly. Check that probe failure gives missing water temperature and TDS, then verify recovery. Use clear and increasingly cloudy cups to confirm ADC polarity and that a single bubble does not trigger a sustained turbidity alarm.
4. **GPS.** Start outdoors in open sky and verify increasing satellites, coordinates and plausible speed. Replay valid then no-fix RMC/GGA or interrupt the NMEA feed. Explicit no-fix should clear immediately on its valid sentence and a silent feed should expire after about 3 s. SD rows should continue in both cases.
5. **Motion, weather and leak.** Tilt the hull for more than 1.5 s and rotate it through known magnetic bearings. Compare raw peak acceleration with the two-poll shock flag. Wet the same configured pad across two polls and check the buzzer, hazard 5, SD event row and next eligible radio transmission. Dry the pads before clearing with `r`. Compare humidity and pressure with a reference and exercise the storm rule using a recorded pressure series or a temporary lower bench threshold.
6. **Radio, LED and power.** With the antenna attached and receiver RF settings matched, check the 29-field packet, CRC reception, TX sequence gaps and RSSI/SNR across measured distances. Verify a roughly 100 ms pulse every 3 s while online, and a dark LED with the radio absent. Scope the 3.3 V/5 V rails during TX and SD writes. Repeat with a non-critical sensor absent and check the health flag plus continued logging.
7. **First water trial.** Begin with a tethered test in calm water and plan retrieval from dry ground with an adult. Treat the hazard rules as experimental buoy observations and use official flood alerts for safety decisions. [India National Disaster Management Authority](https://sachet.ndma.gov.in/)

### Verification completed

The patched attachment compiled for the Mega 2560 with the versions above, including the optional static-RadioLib build. The v1 TDS sections and calibration constants were compared directly against the attachment. Software checks covered GPS acquisition and expiry, hazard priority and pressure trend, LED timing across `millis()` wrap, and packet formatting with missing and extreme values. The physical radio, sensor accuracy, card power-loss behavior, and field range still require the bench tests.

## Appendix. Manual replacements

Copy the headers beside the original sketch in your working copy. Follow each item using the original line numbers. Replace every listed range, including the old closing line at 1844. The final include supplies the Arduino entry points.

**1045–1844 — Insert complete v1.1 setup and loop**

```cpp
#include "v1_1_hooks.h"  // v1.1 setup() and loop()
```

**956–970 — Confirm leak per pad and keep the latch**

```cpp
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
```

**950 — Delete these original lines.**

**945 — Clear pad counts on read failure**

```cpp
  if (!mprReadTouched(mask)) {
    mprHasReading = false;
    memset(leakPadHits, 0, sizeof(leakPadHits));
```

**932 — Clear pad counts while offline**

```cpp
    mprHasReading = false;
    anyLeakPadActive = false;
    memset(leakPadHits, 0, sizeof(leakPadHits));
```

**862–876 — Preserve tilt and update motion conditioning**

```cpp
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
```

**843 — Delete these original lines.**

**838 — Reset motion validity on failed pull**

```cpp
  if (!mpuReadRegs(0x3B, raw, 6)) {
    gravityUsable = imuHasReading = false;
    hazards.resetMotion();
```

**834 — Wait for MPU wake without delay**

```cpp
  if (now - mpuWakeMs < 50 ||
      now - lastImuPollMs < IMU_POLL_MS) return;
```

**830 — Update MPU retry diagnostic**

```cpp
      else       Serial.println(F("[WARN] MPU6050 missing at 0x69; check AD0"));
```

**800–819 — Replace MPU6050 init**

```cpp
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
```

**674–769 — Delete these original lines.**

**599–653 — Replace water-quality driver hooks**

```cpp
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
```

**394–423 — Replace temperature acquisition only**

```cpp
void updateTemperature()
{
  waterProbe.tick(millis(), TEMP_SAMPLE_INTERVAL, WQ_RETRY_MS,
                  temperatureValid, waterTemperature, lastTempSample);
}
```

**334–342 — Replace DS18B20 object and ROM buffer**

```cpp
// ---------------- SENSOR OBJECT & STATE ----------------

buoy11::WaterProbe waterProbe(TEMP_PIN);

bool temperatureValid = false;
```

**298–306 — Replace the TDS integration comment**

```cpp
// The v1 TDS constants, ADC path, median, polynomial and calibration remain here.
// DS18B20 acquisition uses an externally powered probe with a timed conversion.
```

**266–292 — Delete these original lines.**

**250–259 — Delete these original lines.**

**244 — Replace shared leak debounce counter**

```cpp
uint8_t leakPadHits[12]{};
bool anyLeakPadActive = false, mprHasReading = false;
```

**230–235 — Replace obsolete motion-alert state**

```cpp
bool imuHasReading = false, gravityUsable = false;
uint32_t mpuWakeMs = 0;
buoy11::Vec3 gravity{};
float rollDeg = NAN, pitchDeg = NAN;
```

**198–220 — Delete these original lines.**

**156–192 — Delete these original lines.**

**143–151 — Use the current MPR121 API spelling**

```cpp
#define MPR121_SET_THRESHOLDS(t, r) mpr.setThresholds((t), (r))
```

**124–125 — Move MPU6050 off RTC address**

```cpp
// DS3231 has fixed address 0x68. Wire MPU6050 AD0 high to its logic rail.
const uint8_t MPU_ADDR_PRIMARY = 0x69;
```

**39–119 — Replace modem config with buzzer and hazard configuration**

```cpp
// Original active buzzer on D8.
const uint8_t BUZZER_PIN = 8;
const uint8_t BUZZER_ON_LEVEL = HIGH;
const uint8_t BUZZER_OFF_LEVEL = LOW;

static buoy11::HazardEngine hazards;
```

**30 — Delete these original lines.**

**28 — Insert sensor module include**

```cpp
#include "field_sensors.h"
```

**1–25 — Replace intro**

```cpp
/* AERONYX Drift Buoy v1.1 | Arduino Mega 2560
   v1 water-quality math, LoRa/SD, GPS, DS3231 and field hazards.
   Wiring and module settings are in README_v1_1_Integration.md. */
```
