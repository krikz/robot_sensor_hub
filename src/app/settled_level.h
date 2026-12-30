// Уровень с выдержкой. Чистая логика без железа.
#pragma once

#include <stdint.h>

namespace app {

// Смена засчитывается, когда новый уровень продержался своё время подряд: rise_ms - для единицы, fall_ms - для
// нуля. Дребезг контактов, наводка от моторов и брызги состояние не переключают.
class SettledLevel {
public:
    explicit SettledLevel(uint16_t settle_ms) : SettledLevel(settle_ms, settle_ms) {}
    SettledLevel(uint16_t rise_ms, uint16_t fall_ms) : rise_ms_(rise_ms), fall_ms_(fall_ms) {}

    bool update(uint32_t now_ms, bool level) {
        if (level == level_) {
            changing_ = false;
        } else if (!changing_) {
            changing_ = true;
            since_ms_ = now_ms;
        } else if (now_ms - since_ms_ >= (level ? rise_ms_ : fall_ms_)) {
            level_ = level;
            changing_ = false;
        }
        return level_;
    }

private:
    uint16_t rise_ms_;
    uint16_t fall_ms_;
    uint32_t since_ms_ = 0;
    bool level_ = false;
    bool changing_ = false;
};

}  // namespace app
