#include "drivers/water.h"

#include <Arduino.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {
constexpr uint32_t kPeriodMs = 100;
}  // namespace

void WaterSensors::begin() {
    for (uint8_t pin : board::kWaterPin) {
        pinMode(pin, INPUT_PULLDOWN);   // в покое на дорожках ноль
    }
}

void WaterSensors::poll(uint32_t now_ms) {
    if (!pulled_up_) {
        if (now_ms - last_ms_ >= kPeriodMs) {
            last_ms_ = now_ms;
            pulled_up_ = true;
            for (uint8_t pin : board::kWaterPin) {
                pinMode(pin, INPUT_PULLUP);
            }
        }
        return;
    }
    // Прошлый проход включил подтяжку не меньше полумиллисекунды назад: ёмкость провода уже зарядилась.
    pulled_up_ = false;
    mask_ = 0;
    for (uint8_t sensor = 0; sensor < rsh::kWaterSensors; ++sensor) {
        const uint8_t pin = board::kWaterPin[sensor];
        const bool wet = digitalRead(pin) == LOW;
        pinMode(pin, INPUT_PULLDOWN);
        if (wet_[sensor].update(now_ms, wet)) {
            mask_ |= static_cast<uint8_t>(1u << sensor);
        }
    }
}

}  // namespace drivers
