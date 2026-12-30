// Датчики воды на дне корпуса: у каждого две дорожки, между выводом разъёма «s» и землёй.
//
// Вода соединяет дорожки, и вывод, подтянутый к 3,3 В, падает к нулю. Подтяжка включается на один проход
// основного цикла раз в 100 мс: под постоянным напряжением мокрые дорожки разъело бы за часы. Оборванный
// провод выглядит как «сухо» - датчик проверяют мокрой салфеткой, прошивка обрыва не увидит.
#pragma once

#include <stdint.h>

#include "app/settled_level.h"
#include "proto/rsh_messages.h"

namespace drivers {

class WaterSensors {
public:
    static constexpr uint16_t kWetMs = 500;    // брызги не в счёт
    static constexpr uint16_t kDryMs = 5000;   // лужа плещется: «сухо» - это пять секунд сухо подряд

    void begin();
    void poll(uint32_t now_ms);
    uint8_t mask() const { return mask_; }     // бит N - датчик N мокрый

private:
    app::SettledLevel wet_[rsh::kWaterSensors] = {app::SettledLevel(kWetMs, kDryMs),
                                                  app::SettledLevel(kWetMs, kDryMs)};
    uint32_t last_ms_ = 0;
    uint8_t mask_ = 0;
    bool pulled_up_ = false;
};

}  // namespace drivers
