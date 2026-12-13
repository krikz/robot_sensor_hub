#include "drivers/hx711.h"

#include <Arduino.h>
#include <pico/time.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {
constexpr uint32_t kPresentWindowMs = 1500;
constexpr uint32_t kMinIntervalMs = 10;     // HX711 выдаёт 10 или 80 отсчётов в секунду
constexpr uint8_t kStreakToTrust = 3;       // столько верных чтений подряд - микросхема на месте
constexpr float kSmoothing = 0.25f;
}  // namespace

void Hx711::begin() {
    pinMode(board::kHxClockPin, OUTPUT);
    digitalWrite(board::kHxClockPin, LOW);
    // Подтяжка: без подключённых весов линия данных читается единицей - «отсчёт не готов».
    pinMode(board::kHxDataPin, INPUT_PULLUP);
}

// 24 бита старшим вперёд и 25-й импульс (канал A, усиление 128). Прерывания закрыты на
// всё чтение, около 150 мкс: если SCK задержится в единице дольше 60 мкс, HX711 уснёт.
int32_t Hx711::read_sample(bool* valid) {
    uint32_t value = 0;
    noInterrupts();
    for (uint8_t bit = 0; bit < 24; ++bit) {
        digitalWrite(board::kHxClockPin, HIGH);
        busy_wait_us_32(3);   // данные идут через преобразователь уровня с подтяжкой 10 кОм
        value = (value << 1) | (digitalRead(board::kHxDataPin) ? 1u : 0u);
        digitalWrite(board::kHxClockPin, LOW);
        busy_wait_us_32(2);
    }
    digitalWrite(board::kHxClockPin, HIGH);
    busy_wait_us_32(3);
    digitalWrite(board::kHxClockPin, LOW);
    busy_wait_us_32(2);
    // После 25-го импульса настоящая микросхема поднимает линию данных до следующего отсчёта.
    *valid = digitalRead(board::kHxDataPin) == HIGH;
    interrupts();
    if (value & 0x800000u) {
        value |= 0xFF000000u;   // знак 24-битного числа
    }
    return static_cast<int32_t>(value);
}

bool Hx711::poll(uint32_t now_ms) {
    if (now_ms - last_attempt_ms_ < kMinIntervalMs) {
        return false;
    }
    if (digitalRead(board::kHxDataPin) == HIGH) {
        return false;   // отсчёт не готов или весов нет
    }
    last_attempt_ms_ = now_ms;
    bool valid = false;
    const int32_t sample = read_sample(&valid);
    if (!valid) {
        good_streak_ = 0;
        return false;
    }
    if (good_streak_ < kStreakToTrust) {
        ++good_streak_;
        filtered_ = static_cast<float>(sample);
        if (good_streak_ < kStreakToTrust) {
            return false;
        }
    }
    raw_ = sample;
    filtered_ += (static_cast<float>(sample) - filtered_) * kSmoothing;
    last_sample_ms_ = now_ms;
    seen_ = true;
    return true;
}

bool Hx711::present(uint32_t now_ms) const {
    return seen_ && (now_ms - last_sample_ms_) < kPresentWindowMs;
}

}  // namespace drivers
