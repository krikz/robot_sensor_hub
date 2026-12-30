// Имитация датчиков для модуля без платы хаба: отладка всего стека, пока плату делают.
//
// Имитация подменяет только то, что дали бы драйверы: температуры, обороты, напряжения, ток,
// отсчёты весов, сетки дальномеров, воду и газ. Заряд, «в доке», «заряжаемся» и автоматика кулеров
// считаются тем же кодом, что и на настоящем железе. В каждом Status стоит признак имитации.
#pragma once

#include <stdint.h>

#include "app/hub_state.h"

namespace app {

struct SimMeasurements {
    float v12_v = 0.0f;
    float dock_v = 0.0f;
    float battery_v = 0.0f;
    float current_a = 0.0f;
    int32_t load_raw = 0;
};

class Simulation {
public:
    // Сценарий батареи: 6 минут разряда 40,8 -> 36,0 В, затем 3,5 минуты зарядки в доке
    // до 41,9 В и полминуты «полная, стоим в доке». Один круг - 10 минут при ускорении 1.
    static constexpr float kCycleSeconds = 600.0f;
    static constexpr float kDockAtSeconds = 360.0f;
    static constexpr float kFullAtSeconds = 570.0f;

    void reset();
    void set_speed(uint8_t speed);
    uint8_t speed() const { return speed_; }

    // Шаг на dt_ms настоящего времени. Пишет в state температуры, обороты и сетки дальномеров,
    // возвращает «измерения» питания и весов для общей обработки.
    SimMeasurements step(HubState& state, uint32_t dt_ms);

    float scenario_seconds() const { return clock_s_; }

private:
    float noise(float amplitude);
    void step_thermal(HubState& state, float dt_s);
    void step_fans(HubState& state, float dt_s);
    void step_tof(HubState& state, uint32_t dt_ms);
    SimMeasurements power_at(float phase_s);

    float temps_c_[rsh::kTempChannels] = {};
    float rpm_[rsh::kFanCount] = {};
    float clock_s_ = 0.0f;
    uint32_t tof_elapsed_ms_ = 0;
    uint8_t tof_next_ = 0;
    uint32_t random_ = 0x1234ABCDu;
    uint8_t speed_ = 1;
    bool started_ = false;
};

}  // namespace app
