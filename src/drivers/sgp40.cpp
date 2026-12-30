#include "drivers/sgp40.h"

#include <Arduino.h>

#include "board/yd_rp2040_hub.h"
#include "drivers/crc8.h"

namespace drivers {

namespace {
constexpr uint8_t kMeasureRaw[2] = {0x26, 0x0F};
constexpr uint32_t kMeasureMs = 32;            // по паспорту - не больше 30 мс
constexpr uint8_t kMissesToDrop = 3;           // столько измерений подряд без ответа - датчик пропал
constexpr uint16_t kDefaultHumidity = 0x8000;  // 50 %
constexpr uint16_t kDefaultTemp = 0x6666;      // 25 °C

uint16_t to_ticks(int32_t value, int32_t full_scale) {
    if (value <= 0) {
        return 0;
    }
    return value >= full_scale ? 0xFFFF : static_cast<uint16_t>(static_cast<int64_t>(value) * 0xFFFF / full_scale);
}

void write_word(TwoWire& bus, uint16_t word) {
    const uint8_t bytes[2] = {static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word)};
    bus.write(bytes, sizeof(bytes));
    bus.write(crc8(bytes, sizeof(bytes)));
}
}  // namespace

void Sgp40::start(int16_t temp_c100, uint8_t rh_half_pct) {
    if (phase_ != Phase::kIdle) {
        return;
    }
    const bool known = temp_c100 != rsh::kTempInvalid && rh_half_pct != rsh::kHumidityInvalid;
    humidity_ticks_ = known ? to_ticks(rh_half_pct, 200) : kDefaultHumidity;
    temp_ticks_ = known ? to_ticks(temp_c100 + 4500, 17500) : kDefaultTemp;   // от -45 до 130 °C
    phase_ = Phase::kCommand;
}

bool Sgp40::poll(uint32_t now_ms) {
    switch (phase_) {
        case Phase::kIdle:
            return false;

        case Phase::kCommand:
            if (!send_command()) {
                finish(now_ms, false);
                return true;
            }
            sent_at_ms_ = now_ms;
            phase_ = Phase::kWait;
            return false;

        case Phase::kWait:
            if (now_ms - sent_at_ms_ >= kMeasureMs) {
                phase_ = Phase::kRead;
            }
            return false;

        case Phase::kRead:
            finish(now_ms, read_answer());
            return true;
    }
    return false;
}

bool Sgp40::send_command() {
    if (!mux_.select(channel_)) {
        return false;
    }
    TwoWire& bus = mux_.bus();
    bus.beginTransmission(board::kGasAddress);
    bus.write(kMeasureRaw, sizeof(kMeasureRaw));
    write_word(bus, humidity_ticks_);
    write_word(bus, temp_ticks_);
    return bus.endTransmission() == 0;
}

bool Sgp40::read_answer() {
    TwoWire& bus = mux_.bus();
    uint8_t answer[3] = {};
    if (!mux_.select(channel_) || bus.requestFrom(board::kGasAddress, static_cast<uint8_t>(3)) != 3) {
        return false;
    }
    for (uint8_t& byte : answer) {
        byte = static_cast<uint8_t>(bus.read());
    }
    if (crc8(answer, 2) != answer[2]) {
        return false;
    }
    const uint16_t raw = static_cast<uint16_t>(answer[0] << 8 | answer[1]);
    raw_ = raw == rsh::kGasNone ? static_cast<uint16_t>(raw - 1) : raw;
    return true;
}

void Sgp40::finish(uint32_t now_ms, bool ok) {
    mux_.disable();
    phase_ = Phase::kIdle;
    if (ok) {
        if (!present_) {
            present_since_ms_ = now_ms;
        }
        present_ = true;
        seen_ = true;
        misses_ = 0;
    } else if (present_ && ++misses_ >= kMissesToDrop) {
        present_ = false;
    }
}

void Sgp40::forget() {
    phase_ = Phase::kIdle;
    present_ = false;
    seen_ = false;
    misses_ = 0;
}

uint16_t Sgp40::heated_s(uint32_t now_ms) const {
    if (!present_) {
        return 0;
    }
    const uint32_t seconds = (now_ms - present_since_ms_) / 1000u;
    return seconds > 0xFFFF ? 0xFFFF : static_cast<uint16_t>(seconds);
}

}  // namespace drivers
