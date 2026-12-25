// Дальномеры: до восьми VL53L5CX за мультиплексором TCA9548A, по одному на канал.
//
// За один вызов poll() - не больше одной операции на шине. Запуск датчиков и чтение кадров идут через одну:
// пока одному датчику четыре секунды грузится программа, остальные продолжают мерить.
#pragma once

#include <stdint.h>

#include "app/hub_state.h"
#include "drivers/i2c_mux.h"
#include "drivers/tof_port.h"
#include "drivers/vl53l5cx.h"
#include "drivers/vl53l5cx_setup.h"

namespace drivers {

// Что случилось с дальномером: одна строка журнала.
struct TofEvent {
    enum class Kind : uint8_t {
        kStarted,        // меряет: side, rate_hz, took_ms
        kNotFound,       // на канале никого
        kWrongChip,      // другой датчик: chip_id, chip_revision
        kStartFailed,    // не запустился: stage, retry_s
        kLost,           // перестал отдавать кадры
    };
    Kind kind = Kind::kStarted;
    uint8_t sensor = 0;
    uint8_t side = 0;
    uint8_t rate_hz = 0;
    uint8_t chip_id = 0;
    uint8_t chip_revision = 0;
    uint8_t retry_s = 0;
    uint32_t took_ms = 0;
    const char* stage = "";
};

class TofBank {
public:
    explicit TofBank(I2cMux& mux) : mux_(mux), port_(mux), setup_(port_) {}

    // Какие датчики должны мерить, с какой сеткой (4 или 8 зон на сторону) и частотой.
    // Снятые датчики останавливаются, новые запускаются, работающие перенастраиваются на ходу.
    void request(uint8_t mask, uint8_t side, uint8_t rate_hz);

    // Один шаг. true - случилось событие, оно в event.
    bool poll(uint32_t now_ms, app::HubState& state, TofEvent* event);

    bool active() const;    // хоть один датчик меряет
    bool fault() const;     // включённый датчик не найден, не запустился или замолчал
    bool mux_failed() const { return mux_failed_; }    // в последнем вызове не ответил мультиплексор

private:
    enum class Trouble : uint8_t { kNone, kMissing, kWrongChip, kNoStart };

    struct Sensor {
        bool running = false;       // меряет, кадры забираем
        bool needs_stop = false;    // снят с работы, но сам ещё меряет
        uint8_t side = 0;
        uint8_t rate_hz = 0;
        uint8_t last_count = 0xFF;    // номер прошлого кадра
        uint8_t failures = 0;         // неудачных запусков подряд
        Trouble trouble = Trouble::kNone;
        bool retry_wait = false;
        uint32_t retry_at_ms = 0;
        uint32_t last_frame_ms = 0;
        uint32_t next_check_ms = 0;
        uint8_t nvm[vl53l5cx::kOffsetSize] = {};    // заводская калибровка: нужна при каждой смене сетки
    };

    static constexpr uint8_t kNobody = 0xFF;

    bool wanted(uint8_t index) const { return (mask_ >> index) & 1u; }
    bool find_silent(uint32_t now_ms, app::HubState& state, TofEvent* event);
    bool run_setup(uint32_t now_ms, TofEvent* event, bool* used_bus);
    bool pick_job(uint32_t now_ms);
    void begin_job(Vl53l5cxSetup::Job job, uint8_t index, uint32_t now_ms);
    bool job_done(Vl53l5cxSetup::Job job, Vl53l5cxSetup::Outcome outcome, uint32_t now_ms, TofEvent* event);
    bool run_reader(uint32_t now_ms, app::HubState& state);
    uint8_t most_overdue(uint32_t now_ms) const;
    bool bus_passed(BusResult result, uint32_t now_ms, Sensor& sensor);
    void mux_lost(uint32_t now_ms);
    void mux_works(uint32_t now_ms);
    void forgive_silence(uint32_t now_ms);

    I2cMux& mux_;
    TofPort port_;
    Vl53l5cxSetup setup_;

    uint8_t mask_ = 0;
    uint8_t side_ = 4;
    uint8_t rate_hz_ = 5;
    Sensor sensors_[rsh::kTofSensors];

    bool setup_turn_ = true;
    uint32_t polled_at_ms_ = 0;
    uint32_t job_from_ms_ = 0;
    uint8_t last_started_ = rsh::kTofSensors - 1;

    uint8_t reading_ = kNobody;    // чей кадр сейчас принимаем
    uint16_t read_at_ = 0;
    uint32_t frame_ready_ms_ = 0;
    uint8_t frame_[vl53l5cx::kFrameSizeMax] = {};

    bool mux_failed_ = false;
    bool mux_resetting_ = false;
    uint8_t mux_misses_ = 0;       // отказов подряд
    uint32_t mux_reset_at_ms_ = 0;
};

}  // namespace drivers
