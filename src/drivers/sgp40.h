// Датчик газа SGP40 у батареи: сырой отсчёт раз в секунду.
//
// Стоит на том же порту мультиплексора, что и датчик температуры батареи. Нагреватель датчика включает первое
// измерение, и он горит, пока датчик опрашивают; после включения отсчёт садится на место около минуты.
// Измерение разбито на шаги, как у AHT30: основной цикл не ждёт 30 мс, которые датчик меряет.
#pragma once

#include <stdint.h>

#include "drivers/i2c_mux.h"
#include "proto/rsh_messages.h"

namespace drivers {

class Sgp40 {
public:
    Sgp40(I2cMux& mux, uint8_t channel) : mux_(mux), channel_(channel) {}

    // Начать измерение. Поправка - температура и влажность воздуха рядом; rsh::kTempInvalid - их нет.
    void start(int16_t temp_c100, uint8_t rh_half_pct);
    // Один шаг. true - измерение закончено, удачно или нет.
    bool poll(uint32_t now_ms);
    bool busy() const { return phase_ != Phase::kIdle; }
    // Мультиплексора не видно: о датчике сказать нечего.
    void forget();

    bool lost() const { return seen_ && !present_; }          // отвечал и пропал
    uint16_t raw() const { return present_ ? raw_ : rsh::kGasNone; }
    uint16_t heated_s(uint32_t now_ms) const;                 // сколько секунд отвечает без перерыва

private:
    enum class Phase : uint8_t { kIdle, kCommand, kWait, kRead };

    bool send_command();
    bool read_answer();
    void finish(uint32_t now_ms, bool ok);

    I2cMux& mux_;
    uint8_t channel_;
    Phase phase_ = Phase::kIdle;
    uint16_t humidity_ticks_ = 0;
    uint16_t temp_ticks_ = 0;
    uint16_t raw_ = 0;
    uint32_t sent_at_ms_ = 0;
    uint32_t present_since_ms_ = 0;
    uint8_t misses_ = 0;
    bool present_ = false;
    bool seen_ = false;
};

}  // namespace drivers
