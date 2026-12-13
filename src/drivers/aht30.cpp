#include "drivers/aht30.h"

#include <Arduino.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {
constexpr uint32_t kMeasureMs = 85;       // измерение AHT30 занимает до 80 мс
constexpr uint8_t kMissesToDrop = 3;      // столько кругов подряд без ответа - датчик пропал
constexpr uint8_t kStatusBusy = 0x80;
}  // namespace

// CRC-8 из документации AHT30: полином 0x31, начальное значение 0xFF.
uint8_t aht30_crc8(const uint8_t* data, uint8_t length) {
    uint8_t crc = 0xFF;
    for (uint8_t index = 0; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

bool aht30_parse(const uint8_t data[7], int16_t* temp_c100, uint8_t* rh_half_pct) {
    if (data[0] & kStatusBusy) {
        return false;
    }
    if (aht30_crc8(data, 6) != data[6]) {
        return false;
    }
    const uint32_t raw_humidity = (static_cast<uint32_t>(data[1]) << 12) | (static_cast<uint32_t>(data[2]) << 4) | (data[3] >> 4);
    const uint32_t raw_temp = (static_cast<uint32_t>(data[3] & 0x0F) << 16) | (static_cast<uint32_t>(data[4]) << 8) | data[5];
    // Влажность = raw / 2^20 * 100 %, температура = raw / 2^20 * 200 - 50 °C.
    const uint32_t humidity_half = (raw_humidity * 200u + (1u << 19)) >> 20;
    const int32_t temp = static_cast<int32_t>((static_cast<uint64_t>(raw_temp) * 20000u + (1u << 19)) >> 20) - 5000;
    *rh_half_pct = static_cast<uint8_t>(humidity_half > 200u ? 200u : humidity_half);
    *temp_c100 = static_cast<int16_t>(temp);
    return true;
}

void Aht30Bank::start_cycle(uint32_t now_ms) {
    (void)now_ms;
    if (phase_ != Phase::kIdle) {
        return;
    }
    phase_ = Phase::kTrigger;
    channel_ = 0;
    mux_failed_ = false;
}

bool Aht30Bank::poll(uint32_t now_ms, app::HubState& state) {
    TwoWire& bus = mux_.bus();
    switch (phase_) {
        case Phase::kIdle:
            return false;

        case Phase::kTrigger: {
            triggered_[channel_] = false;
            if (!mux_.select(channel_)) {
                mux_failed_ = true;
            } else {
                bus.beginTransmission(board::kAht30Address);
                bus.write(0xAC);   // команда «измерить»
                bus.write(0x33);
                bus.write(0x00);
                triggered_[channel_] = (bus.endTransmission() == 0);
            }
            if (++channel_ >= rsh::kTempChannels) {
                triggered_at_ms_ = now_ms;
                phase_ = Phase::kWait;
            }
            return false;
        }

        case Phase::kWait:
            if (now_ms - triggered_at_ms_ >= kMeasureMs) {
                channel_ = 0;
                phase_ = Phase::kRead;
            }
            return false;

        case Phase::kRead: {
            app::TempChannel& channel = state.temps[channel_];
            bool ok = false;
            if (triggered_[channel_] && mux_.select(channel_)) {
                uint8_t data[7] = {};
                if (bus.requestFrom(board::kAht30Address, static_cast<uint8_t>(7)) == 7) {
                    for (uint8_t index = 0; index < 7; ++index) {
                        data[index] = static_cast<uint8_t>(bus.read());
                    }
                    ok = aht30_parse(data, &channel.temp_c100, &channel.rh_half_pct);
                }
            }
            if (ok) {
                channel.present = true;
                channel.seen = true;
                misses_[channel_] = 0;
            } else if (channel.present && ++misses_[channel_] >= kMissesToDrop) {
                channel.present = false;
                channel.temp_c100 = rsh::kTempInvalid;
                channel.rh_half_pct = rsh::kHumidityInvalid;
                state.errors |= rsh::err::kTempSensor;
            }
            if (++channel_ >= rsh::kTempChannels) {
                mux_.disable();
                phase_ = Phase::kIdle;
                return true;
            }
            return false;
        }
    }
    return false;
}

}  // namespace drivers
