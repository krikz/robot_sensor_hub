// Плата питания РОББОКСа: цепь аварийного грибка и «снять питание». Чистая логика без железа.
#pragma once

#include <stdint.h>

namespace app {

// Уровень с выдержкой: смена засчитывается, когда продержалась settle_ms подряд. Дребезг контактов
// и наводка от моторов состояние не переключают.
class SettledLevel {
public:
    explicit SettledLevel(uint16_t settle_ms) : settle_ms_(settle_ms) {}

    bool update(uint32_t now_ms, bool level) {
        if (level == level_) {
            changing_ = false;
        } else if (!changing_) {
            changing_ = true;
            since_ms_ = now_ms;
        } else if (now_ms - since_ms_ >= settle_ms_) {
            level_ = level;
            changing_ = false;
        }
        return level_;
    }

private:
    uint16_t settle_ms_;
    uint32_t since_ms_ = 0;
    bool level_ = false;
    bool changing_ = false;
};

// «Снять питание»: отсчёт, потом сигнал «выключись» плате питания.
//
// Просит плата, которая сама сейчас погаснет, поэтому отсчёт идёт до конца и без хоста. Плата питания слышит
// сигнал длиннее 5 мс и через 0,8 с снимает питание со всего робота, а с ним пропадают и 12 В хаба. По ним
// видно, что вышло, если хаб жив от USB. 12 В остались - сигнал повторяется, после трёх раз хаб сдаётся.
class PowerOff {
public:
    enum class Event : uint8_t {
        kNone,
        kSignal,   // начался сигнал «выключись»
        kDone,     // 12 В пропали: питание снято
        kFailed,   // сигнал дали kAttempts раз, а 12 В на месте
    };

    static constexpr uint32_t kSignalMs = 3000;
    static constexpr uint32_t kPauseMs = 2000;
    static constexpr uint32_t kGoneMs = 500;   // короче 12 В могут и просесть
    static constexpr uint8_t kAttempts = 3;

    // Снять питание через seconds секунд; новый срок заменяет прежний.
    void schedule(uint32_t now_ms, uint8_t seconds) {
        cancel();
        phase_ = Phase::kCountdown;
        until_ms_ = now_ms + seconds * 1000u;
        attempts_left_ = kAttempts;
    }

    void cancel() {
        phase_ = Phase::kIdle;
        failed_ = false;
        v12_lost_ = false;
    }

    // Вызывать каждый проход. v12_ok - на клемме хаба есть 12 В, то есть питание ещё не сняли.
    Event update(uint32_t now_ms, bool v12_ok) {
        if (phase_ == Phase::kIdle) {
            return Event::kNone;
        }
        if (phase_ == Phase::kCountdown) {
            return reached(now_ms) ? start_signal(now_ms) : Event::kNone;
        }
        if (v12_gone(now_ms, v12_ok)) {
            phase_ = Phase::kIdle;
            return Event::kDone;
        }
        if (!reached(now_ms)) {
            return Event::kNone;
        }
        if (phase_ == Phase::kPause) {
            return start_signal(now_ms);
        }
        if (--attempts_left_ == 0) {
            phase_ = Phase::kIdle;
            failed_ = true;
            return Event::kFailed;
        }
        phase_ = Phase::kPause;
        until_ms_ = now_ms + kPauseMs;
        return Event::kNone;
    }

    bool pending() const { return phase_ != Phase::kIdle; }
    bool signal() const { return phase_ == Phase::kSignal; }   // держать вывод «выключись»
    bool failed() const { return failed_; }

    // Сколько секунд осталось до сигнала, с округлением вверх.
    uint32_t seconds_left(uint32_t now_ms) const {
        return phase_ == Phase::kCountdown && !reached(now_ms) ? (until_ms_ - now_ms + 999u) / 1000u : 0u;
    }

private:
    enum class Phase : uint8_t { kIdle, kCountdown, kSignal, kPause };

    bool reached(uint32_t now_ms) const { return static_cast<int32_t>(now_ms - until_ms_) >= 0; }

    Event start_signal(uint32_t now_ms) {
        phase_ = Phase::kSignal;
        until_ms_ = now_ms + kSignalMs;
        v12_lost_ = false;
        return Event::kSignal;
    }

    bool v12_gone(uint32_t now_ms, bool v12_ok) {
        if (v12_ok) {
            v12_lost_ = false;
            return false;
        }
        if (!v12_lost_) {
            v12_lost_ = true;
            v12_lost_since_ms_ = now_ms;
        }
        return now_ms - v12_lost_since_ms_ >= kGoneMs;
    }

    Phase phase_ = Phase::kIdle;
    uint32_t until_ms_ = 0;
    uint32_t v12_lost_since_ms_ = 0;
    uint8_t attempts_left_ = 0;
    bool v12_lost_ = false;
    bool failed_ = false;
};

}  // namespace app
