// Светодиоды модуля YD-RP2040: синий на GP25 и цветной WS2812 на GP23.
//
// Цветной на части модулей подключён через перемычку «RGB» на плате модуля; синий работает
// всегда, поэтому состояние показывают оба.
#pragma once

#include <stdint.h>

namespace drivers {

enum class LedMode : uint8_t {
    kBoot,       // белая вспышка при включении
    kIdle,       // хоста нет: короткая синяя вспышка раз в две секунды
    kLinked,     // хост на связи: ровное мигание зелёным раз в секунду
    kSimulation, // имитация датчиков: двойная фиолетовая вспышка раз в секунду
    kError,      // есть ошибка: частое красное мигание
    kManual,     // цвет задал хост
};

class StatusLed {
public:
    void begin();
    void set_mode(LedMode mode) { mode_ = mode; }
    void set_manual_color(uint8_t red, uint8_t green, uint8_t blue);
    void update(uint32_t now_ms);

private:
    void show(bool on, uint8_t red, uint8_t green, uint8_t blue);

    LedMode mode_ = LedMode::kBoot;
    uint8_t manual_[3] = {0, 0, 0};
    uint32_t shown_ = 0xFFFFFFFFu;   // что сейчас на светодиодах, чтобы не слать одно и то же
};

}  // namespace drivers
