// CRC-8 датчиков Sensirion и ASAIR: полином 0x31, начальное значение 0xFF.
#pragma once

#include <stdint.h>

namespace drivers {

inline uint8_t crc8(const uint8_t* data, uint8_t length) {
    uint8_t crc = 0xFF;
    for (uint8_t index = 0; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

}  // namespace drivers
