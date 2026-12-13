// Батарея и док: оценка заряда по напряжению и признаки «в доке», «заряжаемся».
// Чистая логика без железа.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace app {

// Заряд литий-ионного элемента по напряжению, мВ -> %. Это оценка: под нагрузкой она занижена,
// на зарядке завышена. Точнее без счётчика ампер-часов не получить.
inline uint8_t soc_from_cell_mv(uint32_t cell_mv) {
    struct Point {
        uint16_t mv;
        uint8_t pct;
    };
    static const Point curve[] = {
        {3000, 0},  {3300, 5},  {3500, 10}, {3620, 20}, {3700, 30}, {3750, 40},
        {3800, 50}, {3850, 60}, {3920, 70}, {4000, 80}, {4100, 90}, {4200, 100},
    };
    const size_t count = sizeof(curve) / sizeof(curve[0]);
    if (cell_mv <= curve[0].mv) {
        return 0;
    }
    if (cell_mv >= curve[count - 1].mv) {
        return 100;
    }
    for (size_t index = 1; index < count; ++index) {
        if (cell_mv <= curve[index].mv) {
            const uint32_t span_mv = curve[index].mv - curve[index - 1].mv;
            const uint32_t span_pct = curve[index].pct - curve[index - 1].pct;
            const uint32_t above = cell_mv - curve[index - 1].mv;
            return static_cast<uint8_t>(curve[index - 1].pct + (above * span_pct + span_mv / 2) / span_mv);
        }
    }
    return 100;
}

inline uint8_t soc_from_pack_mv(uint32_t pack_mv, uint8_t cells) {
    return soc_from_cell_mv(pack_mv / cells);
}

// Признак «в доке» с гистерезисом и выдержкой: искра на контактах не должна щёлкать состоянием.
class DockDetector {
public:
    DockDetector(uint16_t enter_mv, uint16_t leave_mv, uint8_t samples_to_switch)
        : enter_mv_(enter_mv), leave_mv_(leave_mv), samples_to_switch_(samples_to_switch) {}

    // Вызывать с постоянным шагом. Возвращает текущее состояние.
    bool update(uint16_t dock_mv) {
        const bool wants = docked_ ? (dock_mv >= leave_mv_) : (dock_mv >= enter_mv_);
        if (wants == docked_) {
            streak_ = 0;
        } else if (++streak_ >= samples_to_switch_) {
            docked_ = wants;
            streak_ = 0;
        }
        return docked_;
    }

    bool docked() const { return docked_; }
    void force(bool docked) {
        docked_ = docked;
        streak_ = 0;
    }

private:
    uint16_t enter_mv_;
    uint16_t leave_mv_;
    uint8_t samples_to_switch_;
    uint8_t streak_ = 0;
    bool docked_ = false;
};

// «Заряжаемся»: стоим в доке и батарея ещё не полная. С датчиком тока - ещё и ток идёт в батарею.
inline bool is_charging(bool docked, uint16_t battery_mv, uint8_t cells, bool current_valid, int16_t current_ma) {
    if (!docked) {
        return false;
    }
    if (current_valid) {
        return current_ma > 100;
    }
    const uint32_t full_mv = static_cast<uint32_t>(cells) * 4190u;
    return battery_mv < full_mv;
}

}  // namespace app
