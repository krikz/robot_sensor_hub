// Обмен с дальномером за мультиплексором: выбрать канал и передать или принять один кусок.
#pragma once

#include <stdint.h>

#include "drivers/i2c_mux.h"

namespace drivers {

enum class BusResult : uint8_t {
    kOk,
    kNack,         // датчик не ответил или шина зависла
    kMuxFailed,    // не ответил мультиплексор
};

class TofPort {
public:
    // Больше за раз нельзя: тайм-аут шины 4 мс считается на весь обмен, а 64 байта на 400 кГц идут полторы.
    static constexpr uint8_t kChunk = 64;

    explicit TofPort(I2cMux& mux) : mux_(mux) {}

    BusResult write(uint8_t channel, uint16_t address, const uint8_t* data, uint8_t size);
    BusResult read(uint8_t channel, uint16_t address, uint8_t* data, uint8_t size);

private:
    void send_address(uint16_t address);
    BusResult refused();

    I2cMux& mux_;
};

}  // namespace drivers
