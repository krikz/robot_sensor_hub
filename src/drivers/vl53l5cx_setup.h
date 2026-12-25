// Настройщик одного дальномера VL53L5CX: загрузка его программы, калибровка, сетка, пуск, перенастройка, останов.
//
// Запуск датчика - около четырёх секунд обменов и пауз. Здесь он разложен на шаги: за один вызов poll()
// не больше одной операции на шине (до 64 байт, полторы миллисекунды), паузы отсчитываются без ожидания.
#pragma once

#include <stdint.h>

#include "drivers/tof_port.h"
#include "drivers/vl53l5cx.h"

namespace drivers {

struct SetupStep;

class Vl53l5cxSetup {
public:
    enum class Job : uint8_t {
        kNone,
        kStart,     // полный запуск с загрузкой программы датчика
        kRetune,    // сменить сетку или частоту работающему датчику, без загрузки
        kStop,
    };
    enum class Outcome : uint8_t {
        kBusy,
        kDone,
        kNotFound,     // на канале никто не отвечает
        kWrongChip,    // отвечает другой датчик, см. chip_id()
        kFailed,       // датчик есть, но задание не выполнил, см. stage()
        kMuxFailed,    // отказал мультиплексор; задание остаётся, продолжится с того же шага
    };

    explicit Vl53l5cxSetup(TofPort& port) : port_(port) {}

    // nvm - место под калибровку этого датчика (kOffsetSize байт): запуск её заполняет, перенастройка берёт.
    void begin(Job job, uint8_t channel, uint8_t side, uint8_t rate_hz, uint8_t* nvm);
    void cancel() { job_ = Job::kNone; }

    bool busy() const { return job_ != Job::kNone; }
    Job job() const { return job_; }
    uint8_t channel() const { return channel_; }
    uint8_t side() const { return side_; }
    uint8_t rate_hz() const { return rate_hz_; }

    // Шаг задания. used_bus - была ли операция на шине. Любой итог, кроме kBusy и kMuxFailed, задание завершает.
    Outcome poll(uint32_t now_ms, bool* used_bus);

    const char* stage() const { return stage_; }
    uint8_t chip_id() const { return chip_id_; }
    uint8_t chip_revision() const { return chip_revision_; }

private:
    // Один шаг таблицы - посылка, ожидание ответа, приём; чего шагу не нужно, то пропускается.
    enum class Phase : uint8_t { kPrepare, kSend, kAsk, kSettle, kReceive, kComplete };

    bool advance(uint32_t now_ms);
    bool prepare(uint32_t now_ms);
    bool send();
    bool ask();
    bool settle(uint32_t now_ms);
    bool receive();
    bool complete();

    bool next_step();
    bool finish(Outcome outcome);
    bool passed(BusResult result);
    bool waited(uint32_t now_ms, uint8_t ms);

    void queue_send(uint16_t address, const uint8_t* data, uint16_t size);
    void expect(uint16_t address, uint8_t size, uint8_t index, uint8_t mask, uint8_t value);
    void queue_receive(uint16_t address, uint16_t size);
    void queue_setting_write();
    bool apply_setting(uint8_t name, uint8_t* data) const;

    TofPort& port_;

    Job job_ = Job::kNone;
    uint8_t channel_ = 0;
    uint8_t side_ = 4;
    uint8_t rate_hz_ = 1;
    uint8_t* nvm_ = nullptr;

    uint8_t part_ = 0;                      // какая по счёту таблица шагов идёт
    const SetupStep* step_ = nullptr;
    const SetupStep* last_step_ = nullptr;
    Phase phase_ = Phase::kPrepare;
    bool setting_read_ = false;             // настройка прочитана и поправлена, осталось записать

    uint16_t send_address_ = 0;
    const uint8_t* send_from_ = nullptr;
    uint16_t send_left_ = 0;

    uint16_t ask_address_ = 0;
    uint8_t ask_size_ = 0;                  // 0 - ответа не ждём
    uint8_t ask_index_ = 0;
    uint8_t ask_mask_ = 0;
    uint8_t ask_value_ = 0;
    uint8_t reply_[4] = {};
    uint16_t polls_ = 0;

    uint16_t receive_address_ = 0;
    uint16_t receive_size_ = 0;
    uint16_t received_ = 0;

    bool waiting_ = false;
    uint32_t wait_from_ms_ = 0;
    uint8_t attempts_ = 0;                  // отказов шины подряд на одной операции

    bool used_bus_ = false;
    Outcome outcome_ = Outcome::kBusy;
    const char* stage_ = "";
    uint8_t chip_id_ = 0;
    uint8_t chip_revision_ = 0;

    uint8_t work_[vl53l5cx::kXtalkSize] = {};    // самая длинная посылка, она же место для ответа
};

}  // namespace drivers
