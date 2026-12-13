// Восемь датчиков температуры и влажности AHT30 за мультиплексором TCA9548A.
//
// Опрос идёт маленькими шагами, по одной операции на шине за вызов: основной цикл
// не останавливается на 80 мс, которые датчик тратит на измерение.
#pragma once

#include <stdint.h>

#include "app/hub_state.h"
#include "drivers/i2c_mux.h"

namespace drivers {

// Разбор семи байт ответа AHT30. Возвращает false, если не сошлась контрольная сумма
// или датчик ещё занят. Вынесено отдельно: проверяется тестом без железа.
bool aht30_parse(const uint8_t data[7], int16_t* temp_c100, uint8_t* rh_half_pct);
uint8_t aht30_crc8(const uint8_t* data, uint8_t length);

class Aht30Bank {
public:
    explicit Aht30Bank(I2cMux& mux) : mux_(mux) {}

    // Начать круг опроса всех каналов. Игнорируется, пока идёт предыдущий круг.
    void start_cycle(uint32_t now_ms);
    // Один шаг опроса. Возвращает true в момент, когда круг закончен и state.temps обновлены.
    bool poll(uint32_t now_ms, app::HubState& state);
    bool busy() const { return phase_ != Phase::kIdle; }
    // В последнем круге мультиплексор отказал на записи канала.
    bool mux_failed() const { return mux_failed_; }

private:
    enum class Phase { kIdle, kTrigger, kWait, kRead };

    I2cMux& mux_;
    Phase phase_ = Phase::kIdle;
    uint8_t channel_ = 0;
    uint32_t triggered_at_ms_ = 0;
    bool triggered_[rsh::kTempChannels] = {};
    uint8_t misses_[rsh::kTempChannels] = {};
    bool mux_failed_ = false;
};

}  // namespace drivers
