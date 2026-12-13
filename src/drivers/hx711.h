// АЦП весов HX711: чтение по готовности, без ожиданий в основном цикле.
#pragma once

#include <stdint.h>

namespace drivers {

class Hx711 {
public:
    void begin();

    // Читает отсчёт, если микросхема его приготовила. Возвращает true на новом отсчёте.
    bool poll(uint32_t now_ms);

    int32_t raw() const { return raw_; }
    // Сглаженный отсчёт: по нему считается вес и берётся ноль.
    int32_t filtered() const { return static_cast<int32_t>(filtered_); }
    // Отсчёты приходили в последние полторы секунды.
    bool present(uint32_t now_ms) const;
    // Микросхема отвечала и замолчала.
    bool lost(uint32_t now_ms) const { return seen_ && !present(now_ms); }

private:
    int32_t read_sample(bool* valid);

    int32_t raw_ = 0;
    float filtered_ = 0.0f;
    uint32_t last_sample_ms_ = 0;
    uint32_t last_attempt_ms_ = 0;
    uint8_t good_streak_ = 0;
    bool seen_ = false;
};

}  // namespace drivers
