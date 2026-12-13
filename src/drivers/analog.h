// Аналоговые измерения: 12 В, док, батарея, ток и температура кристалла.
#pragma once

#include <stdint.h>

namespace drivers {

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

    float chip_temp_c();

private:
    float smooth(float previous, float reading) const;

    float v12_mv_ = 0.0f;
    float dock_mv_ = 0.0f;
    float battery_mv_ = 0.0f;
    float current_sensor_mv_ = 0.0f;
    bool primed_ = false;
};

}  // namespace drivers
