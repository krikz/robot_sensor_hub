// Мультиплексор I2C TCA9548A на своей шине.
#pragma once

#include <Wire.h>
#include <stdint.h>

namespace drivers {

class I2cMux {
public:
    I2cMux(TwoWire& bus, uint8_t address, uint8_t reset_pin) : bus_(bus), address_(address), reset_pin_(reset_pin) {}

    void begin(uint8_t sda_pin, uint8_t scl_pin, uint32_t bus_hz);

    // Не ответил - ещё раз после сброса: линию данных мог держать зависший датчик на включённом канале.
    bool probe();                    // мультиплексор отвечает на свой адрес
    bool select(uint8_t channel);    // включить один канал 0..7
    bool disable();                  // отключить все каналы
    void hard_reset();               // импульс на выводе RESET: снимает зависшую шину

    TwoWire& bus() { return bus_; }

private:
    bool read_control();
    bool write_control(uint8_t value);

    TwoWire& bus_;
    uint8_t address_;
    uint8_t reset_pin_;
};

}  // namespace drivers
