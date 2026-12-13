#include "drivers/analog.h"

#include <Arduino.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {

constexpr float kSmoothing = 0.125f;             // постоянная времени около 80 мс при 100 Гц
constexpr float kCurrentSensorMinMv = 300.0f;    // выход ACS712 не опускается ниже 0,5 В
// Рабочий диапазон кристалла RP2040. Без опоры АЦП датчик «показывает» около -1480 °C.
constexpr float kChipMinC = -40.0f;
constexpr float kChipMaxC = 125.0f;
// Датчик кристалла изредка даёт выброс, поэтому мнение об опоре меняют два измерения подряд.
constexpr uint8_t kReferenceDoubts = 2;
constexpr uint8_t kReferenceBootReadings = 3;
// Формула датчика из описания RP2040: 0,706 В при 27 °C, наклон -1,721 мВ/°C.
constexpr float kChipVoltsAt27C = 0.706f;
constexpr float kChipVoltsPerC = 0.001721f;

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
    // Опору сверяем до первого измерения напряжений: иначе плата с мёртвым АЦП успела бы
    // показать батарею 58,9 В и «стоим в доке». Одного возможного показания из трёх достаточно.
    reference_ok_ = false;
    reference_doubts_ = 0;
    for (uint8_t reading = 0; reading < kReferenceBootReadings && !reference_ok_; ++reading) {
        reference_ok_ = chip_temp_plausible(read_chip_temp_c());
    }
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

float Analog::read_chip_temp_c() const {
    return analogReadTemp(board::kAdcReferenceMv / 1000.0f);
}

bool Analog::chip_temp_plausible(float celsius) {
    return celsius > kChipMinC && celsius < kChipMaxC;
}

float Analog::chip_temp_c() {
    const float celsius = read_chip_temp_c();
    if (chip_temp_plausible(celsius) == reference_ok_) {
        reference_doubts_ = 0;
    } else if (++reference_doubts_ >= kReferenceDoubts) {
        reference_ok_ = !reference_ok_;
        reference_doubts_ = 0;
    }
    return celsius;
}

AdcCounts Analog::read_counts() {
    AdcCounts counts;
    counts.dock = static_cast<uint16_t>(analogRead(board::kDockAdcPin));
    counts.battery = static_cast<uint16_t>(analogRead(board::kBatteryAdcPin));
    counts.current = static_cast<uint16_t>(analogRead(board::kCurrentAdcPin));
    counts.v12 = static_cast<uint16_t>(analogRead(board::kV12AdcPin));
    // Ядро отдаёт датчик кристалла уже в градусах; отсчёт восстанавливаем той же формулой.
    const float volts = kChipVoltsAt27C - (read_chip_temp_c() - 27.0f) * kChipVoltsPerC;
    const float chip = volts * 4096.0f / (board::kAdcReferenceMv / 1000.0f);
    counts.chip = chip <= 0.0f ? 0 : (chip >= 4095.0f ? 4095 : static_cast<uint16_t>(chip + 0.5f));
    return counts;
}

}  // namespace drivers
