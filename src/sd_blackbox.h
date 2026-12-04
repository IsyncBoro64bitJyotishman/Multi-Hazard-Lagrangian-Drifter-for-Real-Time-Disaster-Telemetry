#pragma once

#include <Arduino.h>
#include <SdFat.h>
#include "lora_telemetry.h"

namespace buoy11 {
class SdBlackBox {
 public:
  static constexpr uint8_t QUEUE_DEPTH = 4;
  bool online() const { return online_; }
  uint32_t lost() const { return lost_; }

  void begin(uint8_t cs, uint32_t boot, uint32_t now) {
    cs_ = cs;
    retryAt_ = now + 250;
    snprintf_P(filename_, sizeof(filename_), PSTR("B%07lX.CSV"), static_cast<unsigned long>(boot));
  }

  void enqueue(const TelemetrySample &sample) {
    if (count_ == QUEUE_DEPTH) {
      // Keep the most recent samples, including a new hull leak observation.
      head_ = (head_ + 1) % QUEUE_DEPTH;
      --count_;
      ++lost_;
    }
    TelemetrySample &row = queue_[(head_ + count_) % QUEUE_DEPTH];
    row = sample;
    row.sdLost = lost_;
    ++count_;
  }

  bool service(uint32_t now) {
    if (!online_) {
      if (static_cast<int32_t>(now - retryAt_) < 0) return false;
      if (!mount()) fail();
      return true;
    }
    if (!count_) return false;

    const size_t size = formatSample(line_, sizeof(line_) - 1, queue_[head_]);
    if (!size) {
      ++lost_;
    } else {
      line_[size] = '\n';
      if (file_.write(line_, size + 1) != size + 1 || !file_.sync()) {
        fail();
        return true;
      }
      committed_ = file_.curPosition();
    }
    head_ = (head_ + 1) % QUEUE_DEPTH;
    --count_;
    return true;
  }

 private:
  SdFat32 card_;
  File32 file_;
  cid_t cardId_{};
  bool haveCardId_ = false;
  TelemetrySample queue_[QUEUE_DEPTH];
  char line_[RADIO_PAYLOAD_MAX + 1];
  char filename_[13];
  uint32_t committed_ = 0, retryAt_ = 0, lost_ = 0;
  uint8_t cs_ = 0, head_ = 0, count_ = 0;
  bool online_ = false, openedOnce_ = false;

  bool mount() {
    // Hardware SPI shared with SX1268. The SD breakout must release MISO at CS high.
    cid_t id;
    if (!card_.begin(SdSpiConfig(cs_, SHARED_SPI, SD_SCK_MHZ(4))) ||
        !card_.card()->readCID(&id) || !file_.open(filename_, O_RDWR | O_CREAT)) return false;
    if (!haveCardId_ || memcmp(&cardId_, &id, sizeof(id)) != 0 || file_.fileSize() < committed_) {
      cardId_ = id;
      haveCardId_ = true;
      openedOnce_ = false;
      committed_ = 0;
    }
    if (!openedOnce_) {
      // Normally a fresh file each boot. Preserve any older rows if a card/file
      // with the same ID already exists, and ensure new rows start on a new line.
      const uint32_t size = file_.fileSize();
      if (size) {
        if (!file_.seekSet(size - 1)) return false;
        const int last = file_.read();
        if (last < 0) return false;
        committed_ = size;
        if (last != '\n') {
          if (file_.write(static_cast<uint8_t>('\n')) != 1 || !file_.sync()) {
            openedOnce_ = false;
            return false;
          }
          ++committed_;
        }
      }
      openedOnce_ = true;
    }
    // On a same-boot retry, undo any partially written row before retrying.
    if (file_.fileSize() > committed_ && !file_.truncate(committed_)) return false;
    if (file_.fileSize() != committed_ || !file_.seekSet(committed_)) return false;
    if (!committed_) {
      if (file_.println(F("boot,sample,utc_unix,uptime_s,fix,lat_deg,lon_deg,speed_cmps,sats,"
                          "water_cC,tds_dppm,turb_adc,pressure_dhPa,rh_dpct,air_cC,drop_chPa_h,"
                          "tilt_ddeg,roll_ddeg,pitch_ddeg,peak_mg,heading_ddeg,"
                          "leak,pad,hazard,flags_hex,health_hex,sd_lost")) == 0 ||
          file_.getWriteError() || !file_.sync()) return false;
      committed_ = file_.curPosition();
    }
    online_ = true;
    return true;
  }

  void fail() {
    if (file_.isOpen()) file_.close();
    file_.clearWriteError();
    online_ = false;
    retryAt_ = millis() + 5000;
  }
};
} // namespace buoy11
