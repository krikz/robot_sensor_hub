// Таблицы VL53L5CX из драйвера ST: программа датчика, настройки по умолчанию, помеха от стекла,
// команда чтения калибровки. Лежат во флеше платы, в память не копируются.
#pragma once

#include <stdint.h>

namespace drivers::vl53l5cx {

extern const uint8_t (&kFirmware)[86016];
extern const uint8_t (&kDefaultConfiguration)[972];
extern const uint8_t (&kDefaultXtalk)[776];
extern const uint8_t (&kGetNvmCommand)[40];

}  // namespace drivers::vl53l5cx
