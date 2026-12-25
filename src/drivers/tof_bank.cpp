#include "drivers/tof_bank.h"

namespace drivers {

namespace {
constexpr uint32_t kIdleGapMs = 1000;         // опроса не было дольше - тишину датчиков не засчитываем
constexpr uint32_t kSearchPeriodMs = 2000;    // как часто искать датчик, которого нет
constexpr uint8_t kRetryMaxS = 30;            // предел паузы между неудачными запусками
constexpr uint8_t kFailuresReported = 3;      // дальше о той же беде молчим

constexpr uint32_t kNotReadyPauseMs = 4;
constexpr uint32_t kNackPauseMs = 20;
constexpr uint32_t kReadAheadMs = 5;          // насколько раньше срока проверять следующий кадр
constexpr uint32_t kSilentFrames = 3;
constexpr uint32_t kSilentSpareMs = 500;

constexpr uint32_t kMuxPauseMs = 20;          // после сброса мультиплексора
constexpr uint8_t kMuxDead = 5;               // отказов подряд: дело в мультиплексоре, а не в датчиках

uint32_t frame_period_ms(uint8_t rate_hz) {
    return 1000u / rate_hz;
}

bool due(uint32_t now_ms, uint32_t at_ms) {
    return static_cast<int32_t>(now_ms - at_ms) >= 0;
}
}  // namespace

void TofBank::request(uint8_t mask, uint8_t side, uint8_t rate_hz) {
    for (uint8_t i = 0; i < rsh::kTofSensors; ++i) {
        const bool will = (mask >> i) & 1u;
        if (will == wanted(i)) {
            continue;
        }
        Sensor& sensor = sensors_[i];
        const bool in_setup = setup_.busy() && setup_.channel() == i;
        if (in_setup) {
            setup_.cancel();
        }
        if (reading_ == i) {
            reading_ = kNobody;
        }
        // Включённый снова запускаем целиком, даже если остановить его не успели: загрузка начинается с перезапуска.
        sensor.needs_stop = !will && (sensor.running || in_setup);
        sensor.running = false;
        sensor.trouble = Trouble::kNone;
        sensor.failures = 0;
        sensor.retry_wait = false;
    }
    mask_ = mask;
    side_ = side;
    rate_hz_ = rate_hz;
}

bool TofBank::poll(uint32_t now_ms, app::HubState& state, TofEvent* event) {
    mux_failed_ = false;
    if (now_ms - polled_at_ms_ > kIdleGapMs) {
        forgive_silence(now_ms);
    }
    polled_at_ms_ = now_ms;
    if (mux_resetting_) {
        if (now_ms - mux_reset_at_ms_ < kMuxPauseMs) {
            return false;
        }
        mux_resetting_ = false;
    }
    if (mux_misses_ < kMuxDead && find_silent(now_ms, state, event)) {
        return true;
    }
    setup_turn_ = !setup_turn_;
    if (!setup_turn_ && run_reader(now_ms, state)) {
        return false;
    }
    bool used_bus = false;
    const bool happened = run_setup(now_ms, event, &used_bus);
    if (setup_turn_ && !used_bus && !happened) {
        run_reader(now_ms, state);
    }
    return happened;
}

bool TofBank::active() const {
    for (const Sensor& sensor : sensors_) {
        if (sensor.running) {
            return true;
        }
    }
    return false;
}

bool TofBank::fault() const {
    for (const Sensor& sensor : sensors_) {
        if (sensor.trouble != Trouble::kNone) {
            return true;
        }
    }
    return false;
}

bool TofBank::find_silent(uint32_t now_ms, app::HubState& state, TofEvent* event) {
    for (uint8_t i = 0; i < rsh::kTofSensors; ++i) {
        Sensor& sensor = sensors_[i];
        if (!sensor.running) {
            continue;
        }
        const uint32_t limit = kSilentFrames * frame_period_ms(sensor.rate_hz) + kSilentSpareMs;
        if (now_ms - sensor.last_frame_ms <= limit) {
            continue;
        }
        sensor.running = false;
        sensor.trouble = Trouble::kMissing;
        state.tof[i] = app::TofGrid();
        if (reading_ == i) {
            reading_ = kNobody;
        }
        event->kind = TofEvent::Kind::kLost;
        event->sensor = i;
        return true;
    }
    return false;
}

bool TofBank::run_setup(uint32_t now_ms, TofEvent* event, bool* used_bus) {
    if (!setup_.busy() && !pick_job(now_ms)) {
        return false;
    }
    const Vl53l5cxSetup::Job job = setup_.job();
    const Vl53l5cxSetup::Outcome outcome = setup_.poll(now_ms, used_bus);
    if (outcome == Vl53l5cxSetup::Outcome::kMuxFailed) {
        mux_lost(now_ms);
        return false;
    }
    if (*used_bus) {
        mux_works(now_ms);
    }
    return outcome != Vl53l5cxSetup::Outcome::kBusy && job_done(job, outcome, now_ms, event);
}

// Сначала остановки: снятый датчик зря светит и греется. Потом смена сетки, потом запуски - по кругу,
// чтобы датчик, который не запускается, не держал остальных.
bool TofBank::pick_job(uint32_t now_ms) {
    for (uint8_t i = 0; i < rsh::kTofSensors; ++i) {
        if (sensors_[i].needs_stop) {
            begin_job(Vl53l5cxSetup::Job::kStop, i, now_ms);
            return true;
        }
    }
    for (uint8_t i = 0; i < rsh::kTofSensors; ++i) {
        const Sensor& sensor = sensors_[i];
        if (sensor.running && (sensor.side != side_ || sensor.rate_hz != rate_hz_)) {
            begin_job(Vl53l5cxSetup::Job::kRetune, i, now_ms);
            return true;
        }
    }
    for (uint8_t n = 1; n <= rsh::kTofSensors; ++n) {
        const uint8_t i = static_cast<uint8_t>((last_started_ + n) % rsh::kTofSensors);
        const Sensor& sensor = sensors_[i];
        if (wanted(i) && !sensor.running && (!sensor.retry_wait || due(now_ms, sensor.retry_at_ms))) {
            last_started_ = i;
            begin_job(Vl53l5cxSetup::Job::kStart, i, now_ms);
            return true;
        }
    }
    return false;
}

void TofBank::begin_job(Vl53l5cxSetup::Job job, uint8_t index, uint32_t now_ms) {
    Sensor& sensor = sensors_[index];
    sensor.running = false;
    sensor.retry_wait = false;
    if (reading_ == index) {
        reading_ = kNobody;
    }
    job_from_ms_ = now_ms;
    setup_.begin(job, index, side_, rate_hz_, sensor.nvm);
}

bool TofBank::job_done(Vl53l5cxSetup::Job job, Vl53l5cxSetup::Outcome outcome, uint32_t now_ms, TofEvent* event) {
    const uint8_t index = setup_.channel();
    Sensor& sensor = sensors_[index];
    if (job == Vl53l5cxSetup::Job::kStop) {
        sensor.needs_stop = false;    // не ответил на останов - значит, и мерить некому
        return false;
    }
    *event = TofEvent();
    event->sensor = index;
    if (outcome == Vl53l5cxSetup::Outcome::kDone) {
        sensor.running = true;
        sensor.side = setup_.side();
        sensor.rate_hz = setup_.rate_hz();
        sensor.last_count = 0xFF;
        sensor.last_frame_ms = now_ms;
        sensor.next_check_ms = now_ms;
        sensor.failures = 0;
        sensor.trouble = Trouble::kNone;
        event->kind = TofEvent::Kind::kStarted;
        event->side = sensor.side;
        event->rate_hz = sensor.rate_hz;
        event->took_ms = now_ms - job_from_ms_;
        return true;
    }

    const Trouble before = sensor.trouble;
    uint32_t pause_ms = kSearchPeriodMs;
    bool news = true;
    if (outcome == Vl53l5cxSetup::Outcome::kNotFound) {
        sensor.trouble = Trouble::kMissing;
        event->kind = TofEvent::Kind::kNotFound;
        news = before != Trouble::kMissing;
    } else if (outcome == Vl53l5cxSetup::Outcome::kWrongChip) {
        sensor.trouble = Trouble::kWrongChip;
        event->kind = TofEvent::Kind::kWrongChip;
        event->chip_id = setup_.chip_id();
        event->chip_revision = setup_.chip_revision();
        news = before != Trouble::kWrongChip;
    } else {
        // Паузы 2, 4, 8, 16, 30 секунд: каждый запуск занимает шину на четыре секунды.
        const uint8_t shift = sensor.failures < 4 ? sensor.failures : 4;
        const uint8_t doubled = static_cast<uint8_t>(2u << shift);
        event->retry_s = doubled < kRetryMaxS ? doubled : kRetryMaxS;
        event->kind = TofEvent::Kind::kStartFailed;
        event->stage = setup_.stage();
        pause_ms = event->retry_s * 1000u;
        if (sensor.failures < 0xFF) {
            ++sensor.failures;
        }
        sensor.trouble = Trouble::kNoStart;
        news = before != Trouble::kNoStart || sensor.failures <= kFailuresReported;
    }
    sensor.retry_wait = true;
    sensor.retry_at_ms = now_ms + pause_ms;
    return news;
}

// Чтение кадров. true - была операция на шине.
bool TofBank::run_reader(uint32_t now_ms, app::HubState& state) {
    if (reading_ == kNobody) {
        const uint8_t index = most_overdue(now_ms);
        if (index == kNobody) {
            return false;
        }
        Sensor& sensor = sensors_[index];
        uint8_t head[4];
        if (!bus_passed(port_.read(index, 0, head, sizeof(head)), now_ms, sensor)) {
            return true;
        }
        if (!vl53l5cx::frame_ready(head, sensor.last_count)) {
            sensor.next_check_ms = now_ms + kNotReadyPauseMs;
            return true;
        }
        reading_ = index;
        read_at_ = 0;
        frame_ready_ms_ = now_ms;
        return true;
    }

    Sensor& sensor = sensors_[reading_];
    const uint16_t size = vl53l5cx::frame_size(sensor.side);
    const uint16_t left = static_cast<uint16_t>(size - read_at_);
    const uint8_t part = left < TofPort::kChunk ? static_cast<uint8_t>(left) : TofPort::kChunk;
    if (!bus_passed(port_.read(reading_, read_at_, &frame_[read_at_], part), now_ms, sensor)) {
        reading_ = kNobody;
        return true;
    }
    read_at_ = static_cast<uint16_t>(read_at_ + part);
    if (read_at_ < size) {
        return true;
    }

    app::TofGrid& grid = state.tof[reading_];
    reading_ = kNobody;
    const uint8_t count = frame_[0];
    if (!vl53l5cx::parse_frame(frame_, size, sensor.side, grid.dist_mm)) {
        sensor.next_check_ms = now_ms;    // рваный кадр: следующий уже готов
        return true;
    }
    grid.cols = sensor.side;
    grid.rows = sensor.side;
    grid.fresh = true;
    sensor.last_count = count;
    sensor.last_frame_ms = now_ms;
    sensor.next_check_ms = frame_ready_ms_ + frame_period_ms(sensor.rate_hz) - kReadAheadMs;
    return true;
}

uint8_t TofBank::most_overdue(uint32_t now_ms) const {
    uint8_t found = kNobody;
    int32_t longest = -1;
    for (uint8_t i = 0; i < rsh::kTofSensors; ++i) {
        const int32_t late = static_cast<int32_t>(now_ms - sensors_[i].next_check_ms);
        if (sensors_[i].running && late > longest) {
            longest = late;
            found = i;
        }
    }
    return found;
}

bool TofBank::bus_passed(BusResult result, uint32_t now_ms, Sensor& sensor) {
    if (result == BusResult::kMuxFailed) {
        mux_lost(now_ms);
        return false;
    }
    mux_works(now_ms);
    if (result == BusResult::kNack) {
        sensor.next_check_ms = now_ms + kNackPauseMs;
        return false;
    }
    return true;
}

// Не ответил мультиплексор: чаще всего шину держит зависший датчик. Сброс отключает все каналы.
void TofBank::mux_lost(uint32_t now_ms) {
    mux_failed_ = true;
    if (mux_misses_ < 0xFF) {
        ++mux_misses_;
    }
    mux_.hard_reset();
    mux_resetting_ = true;
    mux_reset_at_ms_ = now_ms;
}

void TofBank::mux_works(uint32_t now_ms) {
    if (mux_misses_ >= kMuxDead) {
        forgive_silence(now_ms);
    }
    mux_misses_ = 0;
}

// Кадров не было не по вине датчиков: отсчёт тишины заново.
void TofBank::forgive_silence(uint32_t now_ms) {
    for (Sensor& sensor : sensors_) {
        sensor.last_frame_ms = now_ms;
    }
}

}  // namespace drivers
