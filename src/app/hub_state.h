// Состояние платы: одно место, куда пишут драйверы (или имитация) и откуда читает телеметрия.
#pragma once

#include <stdint.h>

#include "proto/rsh_messages.h"

namespace app {

struct TempChannel {
    bool present = false;          // датчик ответил в последнем опросе
    bool seen = false;             // датчик отвечал хоть раз с момента включения
    int16_t temp_c100 = rsh::kTempInvalid;
    uint8_t rh_half_pct = rsh::kHumidityInvalid;
};

struct FanState {
    uint16_t rpm = 0;
    uint8_t duty = 0;              // 0..255 - то, что сейчас выдано на кулер
    bool automatic = true;
    bool stalled = false;
    bool failsafe = false;
};

struct PowerState {
    uint16_t v12_mv = 0;
    uint16_t dock_mv = 0;
    uint16_t battery_mv = 0;
    int16_t current_ma = 0;
    uint8_t soc_pct = rsh::kSocUnknown;
    bool docked = false;
    bool charging = false;
    bool v12_ok = false;
    bool valid = false;
    bool current_valid = false;
};

struct PowerBoardState {
    bool seen = false;             // видны и батарея, и 12 В от платы питания
    bool estop = false;            // грибок нажат; пока плату не видно - всегда false
    bool power_off = false;        // идёт отсчёт или сигнал «выключись»
};

struct HazardState {
    uint8_t water = 0;             // бит N - датчик воды N мокрый
    uint16_t gas_raw = rsh::kGasNone;
    uint16_t gas_heated_s = 0;     // сколько секунд датчик газа отвечает без перерыва
};

struct LoadState {
    int32_t raw = 0;
    int32_t grams_x10 = 0;
    bool present = false;
    bool tared = false;
};

struct TofGrid {
    uint8_t cols = 0;
    uint8_t rows = 0;
    uint16_t dist_mm[rsh::kTofMaxZones] = {};   // или rsh::kTofNoData, rsh::kTofNoTarget
    bool fresh = false;                          // есть новый кадр, который ещё не отправлен
};

struct HubState {
    TempChannel temps[rsh::kTempChannels];
    FanState fans[rsh::kFanCount];
    PowerState power;
    PowerBoardState power_board;
    HazardState hazard;
    LoadState load;
    TofGrid tof[rsh::kTofSensors];
    uint8_t tof_mask = 0;          // какие дальномеры включены
    uint8_t tof_side = 4;          // зон на сторону: 4 или 8
    uint8_t tof_rate_hz = 5;       // кадров в секунду с каждого дальномера
    int16_t chip_temp_c100 = rsh::kTempInvalid;
    bool hub_present = false;      // модуль стоит в плате хаба
    bool simulation = false;
    uint16_t errors = 0;           // биты rsh::err, копятся до следующего Status
};

}  // namespace app
