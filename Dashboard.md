# Aquadrifter shore dashboard

1. Upload the sketch as supplied to verify reception with USB Serial at 115200. HAT TXD goes to D5 (GPIO14) at 3.3 V logic, with shared ground. Leave HAT RXD and AUX disconnected. Keep both radios in your working Mode 0. Supply the HAT using its existing rated supply. A 5 V UART output needs a level shifter before D5.
2. In Arduino Cloud, add or open your ESP8266 Device and select your exact board. Associate it with a Thing called Aquadrifter Shore. Copy `src/shore_secrets.example.h` to `src/shore_secrets.h`, then enter that Device's ID and secret key plus your 2.4 GHz Wi-Fi credentials. The real secrets file is ignored by Git.
3. Create all 29 variables below with the exact names and types, Read Only permission and On Change policy. Select Geographic Location for Location. This firmware has both the base and extended profiles enabled; confirm your Thing and Cloud plan allow all 29 variables.
4. The project includes `thingProperties.h` for all base and extended variables and has Cloud publishing enabled. In Arduino IDE, add `receiver.h`, `thingProperties.h`, and `shore_secrets.h` as tabs alongside `Aquadrifter_Shore.ino`. In PlatformIO, the required Cloud libraries are declared in `platformio.ini`. Verify/build and upload; keep `shore_secrets.h` private.
5. In Dashboards, create or open a dashboard, select Edit → Add, choose the widget in the table, select Link Variable, choose Aquadrifter Shore and the exact variable, then save. Repeat for each row. A Chart gives history; add a Value linked to the same number if you want a large current reading.
6. Place shoreStatus and gpsCurrent above the Map. Valid charts and the map retain their most recent values during a sensor outage. Before the first valid reading widgets may show defaults. Read numeric values alongside the timestamp, health flags and Serial NA markers. If the ESP loses internet, the dashboard can retain even its last LIVE state; check the Cloud Device online indicator and timestamp. The receiver prints each new sample locally with Wi-Fi disconnected. After reconnection Cloud shows the latest state; it has no offline replay queue.

## Five base widgets

| Label | Widget | Thing variable | Type |
|---|---|---|---|
| Latest timestamp, hazard, leak, health and water validity | Value | `shoreStatus` | String |
| Fresh GPS fix | LED | `gpsCurrent` | Boolean |
| Last valid position | Map | `buoyPosition` | Location |
| Water temperature (°C) | Chart | `waterC` | Float |
| Temperature-compensated TDS (ppm) | Chart | `tdsPpm` | Float |

## Extended widgets

| Label | Widget | Thing variable | Type |
|---|---|---|---|
| Turbidity (raw ADC) | Chart | `turbidityAdc` | Float |
| TDS probe (V) | Chart | `probeVolts` | Float |
| Air temperature (°C) | Chart | `airC` | Float |
| Relative humidity (%) | Chart | `humidityPct` | Float |
| Pressure (hPa) | Chart | `pressureHpa` | Float |
| Pressure drop (hPa/h) | Chart | `pressureDrop` | Float |
| Drift (m/s) | Chart | `driftMps` | Float |
| Drift (km/h) | Chart | `driftKmh` | Float |
| Magnetic heading (degrees) | Chart | `headingDeg` | Float |
| Tilt (degrees) | Chart | `tiltDeg` | Float |
| Roll (degrees) | Chart | `rollDeg` | Float |
| Pitch (degrees) | Chart | `pitchDeg` | Float |
| Peak acceleration (g) | Chart | `peakG` | Float |
| DS3231 internal temperature (°C) | Chart | `hullC` | Float |
| TDS median ADC | Value | `probeAdc` | Integer |
| Satellite count | Value | `satellites` | Integer |
| Triggered electrode | Value | `leakPad` | Integer |
| Hazard bitmask | Value | `hazardFlags` | Integer |
| Health bitmask | Value | `healthFlags` | Integer |
| Radio driver result | Value | `radioCode` | Integer |
| Buoy SD online | LED | `sdOnline` | Boolean |
| Deck LED at sample | LED | `deckLed` | Boolean |
| Buzzer at sample | LED | `buzzerOn` | Boolean |
| Boot, TX, sample, uptime, radio, SD loss and shore counters | Value | `stationDetails` | String |

## PlatformIO in VS Code

Open the included PlatformIO folder as a project. Its `src/main.cpp` is the receiver and `src/thingProperties.h` configures all 29 Cloud variables using credentials from `src/shore_secrets.h`. Create and configure the Thing as above, then build/upload. The serial receiver still works without internet; Cloud values update when the ESP8266 is online.

```ini
lib_deps =
    arduino-libraries/ArduinoIoTCloud
    arduino-libraries/Arduino_ConnectionHandler
```

## Five-minute bench check

1. With both HATs active, confirm that TX advances roughly every five seconds. The shore sketch accepts the buoy's existing average as transmitted.
2. Switch the buoy off for 16 seconds with the shore station still online. Look for STALE on Serial and in shoreStatus. Restart the buoy and verify the new boot ID and resumed data.
3. Remove GPS reception. gpsCurrent should go out when the buoy reports loss of fix, and the last valid map marker should stay put.
4. Disconnect shore Wi-Fi for a minute. Watch local TX numbers and the overflow/gap counters during reconnection. After reconnecting, compare the dashboard timestamp and TDS against the latest Serial page.
5. If waiting persists, bytes staying at zero point to the UART wiring, supply or radio path. Rising bytes without a decoded frame point to the UART rate, packet format, or settings that insert extra bytes inside a frame. AQD1 has no application CRC; header and field validation cannot catch all corruption.
