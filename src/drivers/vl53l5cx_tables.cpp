#include "drivers/vl53l5cx_tables.h"

#include "../../third_party/vl53l5cx_uld/vl53l5cx_buffers.h"

namespace drivers::vl53l5cx {

const uint8_t (&kFirmware)[86016] = VL53L5CX_FIRMWARE;
const uint8_t (&kDefaultConfiguration)[972] = VL53L5CX_DEFAULT_CONFIGURATION;
const uint8_t (&kDefaultXtalk)[776] = VL53L5CX_DEFAULT_XTALK;
const uint8_t (&kGetNvmCommand)[40] = VL53L5CX_GET_NVM_CMD;

}  // namespace drivers::vl53l5cx
