#pragma once

#include <ArduinoIoTCloud.h>
#include <Arduino_ConnectionHandler.h>
#include "shore_secrets.h"

String shoreStatus;
bool gpsCurrent;
CloudLocation buoyPosition;
float waterC;
float tdsPpm;

#if EXTENDED_WIDGETS
float turbidityAdc;
float probeVolts;
float airC;
float humidityPct;
float pressureHpa;
float pressureDrop;
float driftMps;
float driftKmh;
float headingDeg;
float tiltDeg;
float rollDeg;
float pitchDeg;
float peakG;
float hullC;
int probeAdc;
int satellites;
int leakPad;
int hazardFlags;
int healthFlags;
int radioCode;
bool sdOnline;
bool deckLed;
bool buzzerOn;
String stationDetails;
#endif

WiFiConnectionHandler ArduinoIoTPreferredConnection(
  SHORE_WIFI_SSID, SHORE_WIFI_PASSWORD);

inline void initProperties() {
  ArduinoCloud.setBoardId(SHORE_DEVICE_ID);
  ArduinoCloud.setSecretDeviceKey(SHORE_DEVICE_KEY);
  ArduinoCloud.addProperty(shoreStatus, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(gpsCurrent, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(buoyPosition, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(waterC, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(tdsPpm, Permission::Read).publishOnChange(0.0f);
#if EXTENDED_WIDGETS
  ArduinoCloud.addProperty(turbidityAdc, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(probeVolts, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(airC, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(humidityPct, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(pressureHpa, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(pressureDrop, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(driftMps, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(driftKmh, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(headingDeg, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(tiltDeg, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(rollDeg, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(pitchDeg, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(peakG, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(hullC, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(probeAdc, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(satellites, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(leakPad, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(hazardFlags, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(healthFlags, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(radioCode, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(sdOnline, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(deckLed, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(buzzerOn, Permission::Read).publishOnChange(0.0f);
  ArduinoCloud.addProperty(stationDetails, Permission::Read).publishOnChange(0.0f);
#endif
}
