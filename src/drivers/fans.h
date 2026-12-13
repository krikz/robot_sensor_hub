// Два 4-выводных кулера: ШИМ 25 кГц и тахометр.
#pragma once

#include <stdint.h>

namespace drivers {

class Fans {
public:
    void begin();

    // Заполнение на кулере, 0..255 (инверсия выходного каскада спрятана здесь).
    void set_duty(uint8_t fan, uint8_t duty);
    uint8_t duty(uint8_t fan) const { return duty_[fan]; }

    // Пересчёт оборотов; вызывать несколько раз в секунду.
    void update(uint32_t now_ms);
    uint16_t rpm(uint8_t fan) const { return rpm_[fan]; }

private:
    uint8_t duty_[2] = {0, 0};
    uint16_t rpm_[2] = {0, 0};
    uint32_t last_pulse_seen_ms_[2] = {0, 0};
    uint32_t pwm_top_ = 0;
    uint32_t last_update_ms_ = 0;
};

}  // namespace drivers
