#include "drivers/i2c_mux.h"

#include <Arduino.h>

namespace drivers {

namespace {
// Самые длинные операции: 7 байт датчика температуры на 100 кГц - меньше миллисекунды, 64 байта
// дальномера на 400 кГц - полторы. Короткий тайм-аут не даёт зависшей шине остановить основной цикл.
constexpr uint32_t kBusTimeoutMs = 4;
}  // namespace

void I2cMux::begin(uint8_t sda_pin, uint8_t scl_pin, uint32_t bus_hz) {
    pinMode(reset_pin_, OUTPUT);
    hard_reset();
    bus_.setSDA(sda_pin);
    bus_.setSCL(scl_pin);
    bus_.setClock(bus_hz);
    bus_.begin();
    bus_.setTimeout(kBusTimeoutMs, true);
}

void I2cMux::hard_reset() {
    digitalWrite(reset_pin_, LOW);
    delayMicroseconds(50);   // по документации достаточно 6 нс; берём с запасом
    digitalWrite(reset_pin_, HIGH);
    delayMicroseconds(50);
}

bool I2cMux::write_control(uint8_t value) {
    bus_.beginTransmission(address_);
    bus_.write(value);
    return bus_.endTransmission() == 0;
}

// Чтение одного байта (TCA9548A отдаёт регистр каналов): обычный обмен, состояние не меняет.
bool I2cMux::read_control() {
    if (bus_.requestFrom(address_, static_cast<uint8_t>(1)) != 1) {
        return false;
    }
    bus_.read();
    return true;
}

bool I2cMux::probe() {
    if (read_control()) {
        return true;
    }
    hard_reset();
    return read_control();
}

bool I2cMux::select(uint8_t channel) {
    if (channel > 7) {
        return false;
    }
    const uint8_t channels = static_cast<uint8_t>(1u << channel);
    if (write_control(channels)) {
        return true;
    }
    hard_reset();
    return write_control(channels);
}

bool I2cMux::disable() {
    return write_control(0);
}

}  // namespace drivers
