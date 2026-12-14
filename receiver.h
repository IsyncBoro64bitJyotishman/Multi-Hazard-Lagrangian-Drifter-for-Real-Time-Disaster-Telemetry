#pragma once
#include <Arduino.h>
#include <math.h>

// Wire format AQD1: little-endian, IEEE-754 binary32 (Mega and ESP8266).
namespace layoutA {
struct __attribute__((packed)) Packet {
  char magic[4], stamp[40];
  uint32_t tx, boot, seq, uptime;
  uint8_t rtc, hazard;
  uint16_t flags;
  float water, tds, turb, volts;
  int16_t adc;
  int8_t leak, pad;
  float air, rh, pressure, drop;
  int32_t lat, lon;
  int16_t sats;
  uint8_t fix;
  float mps, kmh, heading, tilt, roll, pitch, peak;
  uint16_t health;
  float internal;
  uint32_t lost, done;
  int16_t error;
  uint8_t sd, radio, led, buzz;
};
static_assert(sizeof(Packet)==159, "Unexpected Layout A wire size");
class Cell : public Print {
 public:
  Print &sink;
  uint8_t used = 0;
  bool ok = true;
  explicit Cell(Print &p):sink(p){}
  size_t write(uint8_t c) override {
    ++used;
    if (sink.write(c)==1) return 1;
    ok=false; return 0;
  }
  void column() {
    while(used<35 && ok) write(' ');
    print(F(" | "));
  }
  void val(float x, uint8_t digits) {
    if (isfinite(x)) print(x,digits); else print(F("NA"));
  }
  void coord(int32_t e6, bool fix, bool lat) {
    if (!fix) { print(F("NA")); return; }
    uint32_t n=labs(e6);
    char value[18];
    snprintf(value,sizeof(value),"%lu.%06lu %c",(unsigned long)(n/1000000UL),
             (unsigned long)(n%1000000UL),lat?(e6<0?'S':'N'):(e6<0?'W':'E'));
    print(value);
  }
};
constexpr uint8_t rows = 28;
inline bool render(Print &out,const Packet &s,uint8_t line){
  Cell p(out);
  switch(line){
    case 0:
      p.print(s.stamp);
      break;
    case 1:
      p.print(F("AQUADRIFTER v1.1 - LAGRANGIAN DRIFTER BUOY"));
      break;
    case 2:
      p.print(F("\r\n[OVERVIEW]"));
      break;
    case 3:
      p.print(F("Boot: "));
      p.print(s.boot);
      p.column();
      p.print(F("Sample: "));
      p.print(s.seq);
      break;
    case 4:
      p.print(F("Uptime: "));
      p.print(s.uptime);
      p.print(F(" s"));
      p.column();
      p.print(F("Clock: "));
      p.print(s.rtc?F("RTC OK"):F("RTC FALLBACK"));
      break;
    case 5:
      p.print(F("Hazard: "));
      switch(s.hazard){case 0:p.print(F("NORMAL"));break;case 1:p.print(F("PRE_STORM"));break;case 2:p.print(F("TURBIDITY_SURGE"));break;case 3:p.print(F("CONTAMINATION_ALERT"));break;case 4:p.print(F("FLOOD_SURGE"));break;case 5:p.print(F("HULL_LEAK"));break;default:p.print(F("UNKNOWN"));};
      p.column();
      p.print(F("Hazard flags: 0x"));
      p.print(s.flags,HEX);
      break;
    case 6:
      p.print(F("\r\n[WATER]"));
      break;
    case 7:
      p.print(F("Water temperature: "));
      p.val(s.water,2);
      p.print(F(" C"));
      p.column();
      p.print(F("TDS at 25 C: "));
      p.val(s.tds,1);
      p.print(F(" ppm"));
      break;
    case 8:
      p.print(F("Turbidity: "));
      p.val(s.turb,0);
      p.print(F(" ADC"));
      p.column();
      p.print(F("TDS probe median: "));
      if(s.adc<0)p.print(F("NA"));else p.print(s.adc);
      p.print(F(" ADC"));
      break;
    case 9:
      p.print(F("TDS probe signal: "));
      p.val(s.volts,3);
      p.print(F(" V"));
      p.column();
      p.print(F("Hull leak: "));
      p.print(s.leak<0?F("UNKNOWN"):s.leak?F("LEAK"):F("DRY"));
      break;
    case 10:
      p.print(F("Triggered leak pad: "));
      if(s.pad>=0)p.print(int(s.pad));else p.print(s.leak==0?F("None"):F("NA"));
      break;
    case 11:
      p.print(F("\r\n[ATMOSPHERE - BME280]"));
      break;
    case 12:
      p.print(F("Air temperature: "));
      p.val(s.air,2);
      p.print(F(" C"));
      p.column();
      p.print(F("Relative humidity: "));
      p.val(s.rh,1);
      p.print(F("%"));
      break;
    case 13:
      p.print(F("Pressure: "));
      p.val(s.pressure,1);
      p.print(F(" hPa"));
      p.column();
      p.print(F("Pressure drop: "));
      p.val(s.drop,2);
      p.print(F(" hPa/h"));
      break;
    case 14:
      p.print(F("\r\n[ATTITUDE & LOCATION]"));
      break;
    case 15:
      p.print(F("GPS fix: "));
      p.print(s.fix?F("YES"):F("NO"));
      p.column();
      p.print(F("Satellites: "));
      if(s.sats<0)p.print(F("NA"));else p.print(s.sats);
      break;
    case 16:
      p.print(F("Latitude: "));
      p.coord(s.lat,s.fix,true);
      p.column();
      p.print(F("Longitude: "));
      p.coord(s.lon,s.fix,false);
      break;
    case 17:
      p.print(F("Drift speed: "));
      p.val(s.mps,2);
      p.print(F(" m/s"));
      p.column();
      p.print(F("Drift speed: "));
      p.val(s.kmh,2);
      p.print(F(" km/h"));
      break;
    case 18:
      p.print(F("Magnetic heading: "));
      p.val(s.heading,1);
      p.print(F(" deg"));
      p.column();
      p.print(F("Tilt: "));
      p.val(s.tilt,1);
      p.print(F(" deg"));
      break;
    case 19:
      p.print(F("Roll: "));
      p.val(s.roll,1);
      p.print(F(" deg"));
      p.column();
      p.print(F("Pitch: "));
      p.val(s.pitch,1);
      p.print(F(" deg"));
      break;
    case 20:
      p.print(F("Peak acceleration: "));
      p.val(s.peak,3);
      p.print(F(" g"));
      break;
    case 21:
      p.print(F("\r\n[HEALTH]"));
      break;
    case 22:
      p.print(F("Sensor checks: "));
      p.print(s.health?F("CHECK"):F("All clear"));
      p.column();
      p.print(F("Health flags: 0x"));
      p.print(s.health,HEX);
      break;
    case 23:
      p.print(F("Internal hull temperature: "));
      p.val(s.internal,2);
      p.print(F(" C (DS3231)"));
      break;
    case 24:
      p.print(F("SD card: "));
      p.print(s.sd?F("ONLINE"):F("OFFLINE"));
      p.column();
      p.print(F("Dropped rows: "));
      p.print(s.lost);
      break;
    case 25:
      p.print(F("LoRa: "));
      p.print(s.radio==2?F("TRANSMITTING"):s.radio?F("READY"):F("OFFLINE"));
      p.column();
      p.print(F("Local TX completed: "));
      p.print(s.done);
      break;
    case 26:
      p.print(F("Radio driver code: "));
      p.print(s.error);
      p.column();
      p.print(F("Deck LED: "));
      p.print(s.led?F("ON"):F("OFF"));
      break;
    case 27:
      p.print(F("Buzzer: "));
      p.print(s.buzz?F("ON"):F("OFF"));
      break;
    default:return false;
  }
  p.println();
  return p.ok;
}
}

// A failed candidate can contain the start of the next real packet.
class AqdReader {
 public:
  bool push(uint8_t value, layoutA::Packet &out) {
    bytes[n++] = value;
    align();
    if (n < sizeof(bytes)) return false;
    memcpy(&out, bytes, sizeof(bytes));
    if (valid(out)) {
      n = 0;
      return true;
    }
    ++rejected;
    discard(1);
    align();
    return false;
  }
  uint32_t rejected = 0;

 private:
  uint8_t bytes[sizeof(layoutA::Packet)];
  size_t n = 0;
  void discard(size_t count) {
    n -= count;
    memmove(bytes, bytes + count, n);
  }
  void align() {
    while (n && memcmp(bytes,"AQD1",n < 4 ? n : 4)) discard(1);
  }
  static bool valid(const layoutA::Packet &s) {
    if (memcmp(s.magic, "AQD1", 4) != 0) return false;
    size_t i = 0;
    while (i < sizeof(s.stamp) && s.stamp[i]) {
      if (s.stamp[i] < 32 || s.stamp[i] > 126) return false;
      ++i;
    }
    if (!i || i == sizeof(s.stamp)) return false;
    if (s.fix && (s.lat < -90000000 || s.lat > 90000000 ||
                  s.lon < -180000000 || s.lon > 180000000)) return false;
    return s.fix <= 1 && s.rtc <= 1 && s.sd <= 1 && s.radio <= 2 &&
           s.led <= 1 && s.buzz <= 1 && s.hazard <= 5 &&
           s.leak >= -1 && s.leak <= 1 && s.pad >= -1 && s.pad <= 11;
  }
};
