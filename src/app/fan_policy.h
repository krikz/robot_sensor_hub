// Автоматика кулеров: «температура -> заполнение ШИМ». Чистая логика без железа.
//
// Работает в самой плате, чтобы охлаждение не зависело от того, жив ли хост.
#pragma once

#include <stdint.h>

#include "proto/rsh_messages.h"

namespace app {

struct FanCurve {
    int16_t t_min_c100 = 3000;   // до 30 °C - минимальное заполнение
    int16_t t_max_c100 = 5000;   // от 50 °C - полное
    uint8_t duty_min = 64;       // 25 %
    uint8_t duty_max = 255;
    uint8_t sensor_mask = 0xFF;  // за какими датчиками температуры следит этот кулер
};

constexpr uint8_t kFailsafeDuty = 153;         // 60 %: датчиков нет, а охлаждать надо
constexpr uint32_t kManualTimeoutMs = 10000;   // хост задал обороты и замолчал - возвращаемся в автомат
constexpr uint8_t kDutyDeadband = 6;           // меньше 2,5 % заполнение не дёргаем

inline bool curve_valid(const FanCurve& curve) {
    return curve.t_max_c100 > curve.t_min_c100 && curve.duty_max >= curve.duty_min;
}

inline uint8_t curve_duty(const FanCurve& curve, int16_t temp_c100) {
    if (temp_c100 <= curve.t_min_c100) {
        return curve.duty_min;
    }
    if (temp_c100 >= curve.t_max_c100) {
        return curve.duty_max;
    }
    const int32_t span_temp = static_cast<int32_t>(curve.t_max_c100) - curve.t_min_c100;
    const int32_t span_duty = static_cast<int32_t>(curve.duty_max) - curve.duty_min;
    const int32_t above = static_cast<int32_t>(temp_c100) - curve.t_min_c100;
    return static_cast<uint8_t>(curve.duty_min + above * span_duty / span_temp);
}

struct FanDecision {
    uint8_t duty;
    bool failsafe;
};

// control_temp_c100 - самая горячая исправная точка из маски кулера; kTempInvalid, если таких нет.
inline FanDecision auto_decision(const FanCurve& curve, int16_t control_temp_c100, uint8_t current_duty) {
    if (control_temp_c100 == rsh::kTempInvalid) {
        return {kFailsafeDuty, true};
    }
    const uint8_t target = curve_duty(curve, control_temp_c100);
    const int difference = static_cast<int>(target) - static_cast<int>(current_duty);
    const bool at_limit = (target == curve.duty_min || target == curve.duty_max);
    if (!at_limit && difference > -static_cast<int>(kDutyDeadband) && difference < static_cast<int>(kDutyDeadband)) {
        return {current_duty, false};
    }
    return {target, false};
}

}  // namespace app
