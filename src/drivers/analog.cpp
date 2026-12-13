#include "drivers/analog.h"

#include <Arduino.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {

constexpr float kSmoothing = 0.125f;             // постоянная времени около 80 мс при 100 Гц
constexpr float kCurrentSensorMinMv = 300.0f;    // выход ACS712 не опускается ниже 0,5 В

float adc_millivolts(uint8_t pin) {
    return analogRead(pin) * board::kAdcReferenceMv / board::kAdcFullScale;
}

}  // namespace

void Analog::begin() {
    analogReadResolution(12);
    pinMode(board::kV12AdcPin, INPUT);
    pinMode(board::kDockAdcPin, INPUT);
    pinMode(board::kBatteryAdcPin, INPUT);
    pinMode(board::kCurrentAdcPin, INPUT);
}

float Analog::smooth(float previous, float reading) const {
    if (!primed_) {
        return reading;
    }
    return previous + (reading - previous) * kSmoothing;
}

void Analog::sample() {
    v12_mv_ = smooth(v12_mv_, adc_millivolts(board::kV12AdcPin) / board::kV12Divider);
    dock_mv_ = smooth(dock_mv_, adc_millivolts(board::kDockAdcPin) / board::kHighVoltageGain);
    battery_mv_ = smooth(battery_mv_, adc_millivolts(board::kBatteryAdcPin) / board::kHighVoltageGain);
    current_sensor_mv_ = smooth(current_sensor_mv_, adc_millivolts(board::kCurrentAdcPin) / board::kCurrentDivider);
    primed_ = true;
}

bool Analog::current_sensor_present() const {
    return current_sensor_mv_ > kCurrentSensorMinMv;
}

float Analog::current_a() const {
    if (!current_sensor_present()) {
        return 0.0f;
    }
    return (current_sensor_mv_ - board::kCurrentZeroMv) / board::kCurrentMvPerAmp;
}

float Analog::chip_temp_c() {
    return analogReadTemp(board::kAdcReferenceMv / 1000.0f);
}

}  // namespace drivers
