// Аналоговые измерения: 12 В, док, батарея, ток и температура кристалла.
#pragma once

#include <stdint.h>

namespace drivers {

struct AdcCounts {
    uint16_t dock = 0;
    uint16_t battery = 0;
    uint16_t current = 0;
    uint16_t v12 = 0;
    uint16_t chip = 0;   // датчик кристалла: около 876 при 27 °C
};

class Analog {
public:
    void begin();

    // Один проход по всем каналам со сглаживанием; вызывать около 100 раз в секунду.
    void sample();

    float v12_v() const { return v12_mv_ / 1000.0f; }
    float dock_v() const { return dock_mv_ / 1000.0f; }
    float battery_v() const { return battery_mv_ / 1000.0f; }
    float current_a() const;
    // Датчик тока подключён: на его выходе не ноль (без датчика вход притянут к земле).
    bool current_sensor_present() const;

    // Температура кристалла; заодно сверяет опору АЦП, см. reference_ok(). Вызывать раз в секунду.
    float chip_temp_c();
    static bool chip_temp_plausible(float celsius);

    // У АЦП есть опорное напряжение. Датчик кристалла сидит внутри микросхемы и от платы не зависит,
    // поэтому невозможное показание на нём значит, что АЦП читает мусор на всех каналах. На модуле
    // YD-RP2040 так бывает всегда, пока не запаяна перемычка VREF: все отсчёты равны 4095.
    bool reference_ok() const { return reference_ok_; }

    // Сырые отсчёты 0..4095 для наладки платы (текстовая команда adc).
    AdcCounts read_counts();

private:
    float smooth(float previous, float reading) const;
    float read_chip_temp_c() const;

    float v12_mv_ = 0.0f;
    float dock_mv_ = 0.0f;
    float battery_mv_ = 0.0f;
    float current_sensor_mv_ = 0.0f;
    bool primed_ = false;
    bool reference_ok_ = false;
    uint8_t reference_doubts_ = 0;   // сколько измерений подряд спорят с reference_ok_
};

}  // namespace drivers
