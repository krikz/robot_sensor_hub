#include "app/simulation.h"

#include <math.h>

namespace app {

namespace {

constexpr float kAmbientC = 24.0f;
// На сколько каждая точка греется без обдува: от «угла корпуса» до «возле драйвера моторов».
constexpr float kHeatRiseC[rsh::kTempChannels] = {8.0f, 11.0f, 14.0f, 17.0f, 20.0f, 23.0f, 26.0f, 30.0f};
constexpr float kThermalTauS = 20.0f;
constexpr float kFanMaxRpm[rsh::kFanCount] = {4800.0f, 4200.0f};
constexpr float kFanTauS = 1.5f;
constexpr uint8_t kFanStartDuty = 20;          // ниже кулер не трогается
constexpr int32_t kLoadZeroCounts = 84000;
constexpr float kLoadCountsPerGram = 420.0f;
constexpr float kCleanAirGas = 30000.0f;
constexpr uint16_t kGasHeatedS = 3600;         // датчик газа давно прогрет
constexpr float kTwoPi = 6.2831853f;
constexpr uint32_t kMaxStepMs = 1000;         // длиннее шаг не бывает; больше - это сбой часов, а не время
// Общий период всех законов сценария (20, 120, 180 и 600 с). Часы идут по кругу: число с плавающей
// точкой, растущее сутками, перестаёт замечать прибавку в 20 мс.
constexpr float kScenarioWrapSeconds = 1800.0f;

float clampf(float value, float low, float high) {
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

}  // namespace

void Simulation::reset() {
    for (uint8_t index = 0; index < rsh::kTempChannels; ++index) {
        temps_c_[index] = kAmbientC + 2.0f;
    }
    for (uint8_t index = 0; index < rsh::kFanCount; ++index) {
        rpm_[index] = 0.0f;
    }
    clock_s_ = 0.0f;
    tof_elapsed_ms_ = 0;
    tof_next_ = 0;
    random_ = 0x1234ABCDu;
    started_ = true;
}

void Simulation::set_speed(uint8_t speed) {
    if (speed == 0) {
        return;
    }
    speed_ = speed > 60 ? 60 : speed;
}

// Равномерный шум в пределах +-amplitude (xorshift32: повторяемо от запуска к запуску).
float Simulation::noise(float amplitude) {
    random_ ^= random_ << 13;
    random_ ^= random_ >> 17;
    random_ ^= random_ << 5;
    const float unit = static_cast<float>(random_ & 0xFFFFu) / 32767.5f - 1.0f;
    return unit * amplitude;
}

void Simulation::step_thermal(HubState& state, float dt_s) {
    float cooling = 0.0f;
    for (uint8_t index = 0; index < rsh::kFanCount; ++index) {
        cooling += rpm_[index] / kFanMaxRpm[index];
    }
    cooling /= rsh::kFanCount;
    // Нагрузка робота медленно гуляет: стоит - едет - стоит.
    const float load = 0.75f + 0.25f * sinf(kTwoPi * clock_s_ / 180.0f);
    const float blend = 1.0f - expf(-dt_s / kThermalTauS);
    for (uint8_t index = 0; index < rsh::kTempChannels; ++index) {
        const float target = kAmbientC + kHeatRiseC[index] * load * (1.0f - 0.75f * cooling);
        temps_c_[index] += (target - temps_c_[index]) * blend;
        const float reading = temps_c_[index] + noise(0.05f);
        TempChannel& channel = state.temps[index];
        channel.present = true;
        channel.seen = true;
        channel.temp_c100 = static_cast<int16_t>(lroundf(reading * 100.0f));
        const float humidity = clampf(42.0f - 0.9f * (reading - kAmbientC) + noise(0.3f), 8.0f, 70.0f);
        channel.rh_half_pct = static_cast<uint8_t>(lroundf(humidity * 2.0f));
    }
}

void Simulation::step_fans(HubState& state, float dt_s) {
    const float blend = 1.0f - expf(-dt_s / kFanTauS);
    for (uint8_t index = 0; index < rsh::kFanCount; ++index) {
        const uint8_t duty = state.fans[index].duty;
        const float target = duty < kFanStartDuty ? 0.0f : kFanMaxRpm[index] * (0.12f + 0.88f * duty / 255.0f);
        rpm_[index] += (target - rpm_[index]) * blend;
        const float reading = rpm_[index] > 50.0f ? rpm_[index] + noise(15.0f) : 0.0f;
        state.fans[index].rpm = static_cast<uint16_t>(reading < 0.0f ? 0.0f : reading);
    }
}

void Simulation::step_tof(HubState& state, uint32_t dt_ms) {
    uint8_t enabled = 0;
    for (uint8_t index = 0; index < rsh::kTofSensors; ++index) {
        if (state.tof_mask & (1u << index)) {
            ++enabled;
        }
    }
    if (enabled == 0 || state.tof_rate_hz == 0) {
        tof_elapsed_ms_ = 0;
        return;
    }
    // Дальномеры отдают кадры по очереди, равномерно: как при опросе через мультиплексор.
    uint32_t interval_ms = 1000u / (static_cast<uint32_t>(state.tof_rate_hz) * enabled);
    if (interval_ms == 0) {
        interval_ms = 1;
    }
    tof_elapsed_ms_ += dt_ms;
    uint8_t budget = rsh::kTofSensors;   // не больше одного круга за шаг, даже если шаг затянулся
    while (tof_elapsed_ms_ >= interval_ms && budget-- > 0) {
        tof_elapsed_ms_ -= interval_ms;
        do {
            tof_next_ = static_cast<uint8_t>((tof_next_ + 1) % rsh::kTofSensors);
        } while (!(state.tof_mask & (1u << tof_next_)));
        const uint8_t side = state.tof_side == 8 ? 8 : 4;
        TofGrid& grid = state.tof[tof_next_];
        grid.cols = side;
        grid.rows = side;
        // Перед каждым дальномером своя «стена», которая плавно подходит и отходит.
        const float base = 1200.0f + 800.0f * sinf(kTwoPi * (clock_s_ / 20.0f + tof_next_ / 8.0f));
        for (uint8_t row = 0; row < side; ++row) {
            for (uint8_t col = 0; col < side; ++col) {
                const float skew = 60.0f * (static_cast<float>(col) - (side - 1) / 2.0f);
                const float distance = clampf(base + skew + noise(8.0f), 40.0f, 4000.0f);
                grid.dist_mm[row * side + col] = static_cast<uint16_t>(distance);
            }
        }
        grid.fresh = true;
    }
    if (tof_elapsed_ms_ > 4u * interval_ms) {
        tof_elapsed_ms_ = 0;
    }
}

SimMeasurements Simulation::power_at(float phase_s) {
    SimMeasurements out;
    out.v12_v = 12.05f + noise(0.03f);
    if (phase_s < kDockAtSeconds) {
        const float progress = phase_s / kDockAtSeconds;
        out.current_a = -(2.5f + 1.5f * sinf(phase_s / 7.0f));
        out.battery_v = 40.8f - 4.8f * progress + 0.03f * out.current_a;
        out.dock_v = 0.02f + noise(0.02f);
    } else if (phase_s < kFullAtSeconds) {
        const float progress = (phase_s - kDockAtSeconds) / (kFullAtSeconds - kDockAtSeconds);
        const float shape = (1.0f - expf(-3.5f * progress)) / (1.0f - expf(-3.5f));
        out.battery_v = 36.3f + (41.9f - 36.3f) * shape;
        out.current_a = 2.0f * expf(-3.0f * progress) + 0.12f;
        out.dock_v = clampf(out.battery_v + 0.15f, 0.0f, 42.0f);
    } else {
        out.battery_v = 41.92f;
        out.current_a = 0.03f;
        out.dock_v = 42.0f;
    }
    out.battery_v += noise(0.01f);
    out.current_a += noise(0.02f);
    // Раз в две минуты на весы на 20 секунд «кладут» 350 г.
    const float in_window = fmodf(clock_s_, 120.0f);
    const float grams = (in_window >= 60.0f && in_window < 80.0f) ? 350.0f : 0.0f;
    out.load_raw = kLoadZeroCounts + static_cast<int32_t>(grams * kLoadCountsPerGram + noise(30.0f));
    return out;
}

SimMeasurements Simulation::step(HubState& state, uint32_t dt_ms) {
    if (!started_) {
        reset();
    }
    if (dt_ms > kMaxStepMs) {
        dt_ms = kMaxStepMs;
    }
    // Длинный шаг режется на куски, иначе ускоренное время разносит модель нагрева.
    float remaining_s = dt_ms / 1000.0f * speed_;
    while (remaining_s > 0.0f) {
        const float piece_s = remaining_s > 1.0f ? 1.0f : remaining_s;
        clock_s_ += piece_s;
        if (clock_s_ >= kScenarioWrapSeconds) {
            clock_s_ -= kScenarioWrapSeconds;
        }
        step_fans(state, piece_s);
        step_thermal(state, piece_s);
        remaining_s -= piece_s;
    }
    step_tof(state, dt_ms);
    state.load.present = true;
    // Сухо и чисто: тревогу имитация не поднимает.
    state.hazard.gas_raw = static_cast<uint16_t>(kCleanAirGas + noise(15.0f));
    state.hazard.gas_heated_s = kGasHeatedS;
    return power_at(fmodf(clock_s_, kCycleSeconds));
}

}  // namespace app
