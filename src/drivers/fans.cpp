#include "drivers/fans.h"

#include <Arduino.h>
#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>
#include <pico/time.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {

// Тахометр: прерывание копит сумму периодов между импульсами, основной цикл берёт среднее.
struct TachCounter {
    volatile uint32_t last_edge_us = 0;
    volatile uint32_t period_sum_us = 0;
    volatile uint16_t periods = 0;
    volatile bool primed = false;   // был хотя бы один фронт, от которого можно мерить период
};

TachCounter g_tach[2];

void on_tach_edge(uint8_t fan) {
    TachCounter& tach = g_tach[fan];
    const uint32_t now_us = time_us_32();
    const uint32_t period_us = now_us - tach.last_edge_us;
    if (tach.primed && period_us < board::kFanTachMinPeriodUs) {
        return;   // дребезг и наводка от ШИМ
    }
    if (tach.primed && period_us < 2000000u) {
        tach.period_sum_us += period_us;
        ++tach.periods;
    }
    tach.last_edge_us = now_us;
    tach.primed = true;
}

void on_tach0() { on_tach_edge(0); }
void on_tach1() { on_tach_edge(1); }

constexpr uint32_t kRpmWindowMs = 500;
constexpr uint32_t kStoppedAfterMs = 1500;   // импульсов нет дольше - кулер стоит

}  // namespace

void Fans::begin() {
    const uint32_t system_hz = clock_get_hz(clk_sys);
    pwm_top_ = system_hz / board::kFanPwmHz;   // 5320 шагов при 133 МГц
    for (uint8_t fan = 0; fan < 2; ++fan) {
        const uint8_t pin = board::kFanPwmPin[fan];
        const unsigned slice = pwm_gpio_to_slice_num(pin);
        pwm_config config = pwm_get_default_config();
        pwm_config_set_clkdiv(&config, 1.0f);
        pwm_config_set_wrap(&config, static_cast<uint16_t>(pwm_top_ - 1));
        pwm_init(slice, &config, true);
        // До этой строки вывод в третьем состоянии и кулер идёт на полных оборотах.
        set_duty(fan, 255);
        gpio_set_function(pin, GPIO_FUNC_PWM);

        pinMode(board::kFanTachPin[fan], INPUT_PULLUP);
    }
    attachInterrupt(digitalPinToInterrupt(board::kFanTachPin[0]), on_tach0, FALLING);
    attachInterrupt(digitalPinToInterrupt(board::kFanTachPin[1]), on_tach1, FALLING);
}

void Fans::set_duty(uint8_t fan, uint8_t duty) {
    if (fan >= 2) {
        return;
    }
    duty_[fan] = duty;
    // Плата v2.0: высокий уровень на GPIO открывает транзистор и прижимает вход PWM кулера к земле,
    // поэтому на выводе держим высокий уровень долю (1 - duty / 255) периода.
    // Плата v1.0: вход кулера соединён с выводом напрямую, доля высокого уровня равна заполнению.
    const uint32_t fan_high = (pwm_top_ * duty + 127u) / 255u;
    const uint32_t gpio_high = board::kFanPwmInverted ? pwm_top_ - fan_high : fan_high;
    pwm_set_gpio_level(board::kFanPwmPin[fan], static_cast<uint16_t>(gpio_high));
}

void Fans::update(uint32_t now_ms) {
    if (now_ms - last_update_ms_ < kRpmWindowMs) {
        return;
    }
    last_update_ms_ = now_ms;
    for (uint8_t fan = 0; fan < 2; ++fan) {
        noInterrupts();
        const uint32_t period_sum_us = g_tach[fan].period_sum_us;
        const uint16_t periods = g_tach[fan].periods;
        g_tach[fan].period_sum_us = 0;
        g_tach[fan].periods = 0;
        interrupts();
        if (periods > 0) {
            const uint32_t mean_period_us = period_sum_us / periods;
            const uint32_t rpm = 60000000u / (mean_period_us * board::kFanPulsesPerRev);
            rpm_[fan] = rpm > 65535u ? 65535u : static_cast<uint16_t>(rpm);
            last_pulse_seen_ms_[fan] = now_ms;
        } else if (now_ms - last_pulse_seen_ms_[fan] > kStoppedAfterMs) {
            rpm_[fan] = 0;
            noInterrupts();
            g_tach[fan].primed = false;
            interrupts();
        }
    }
}

}  // namespace drivers
