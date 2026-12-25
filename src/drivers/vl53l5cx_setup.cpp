#include "drivers/vl53l5cx_setup.h"

#include <string.h>

#include "drivers/vl53l5cx_tables.h"

namespace drivers {

namespace {

enum class Op : uint8_t {
    kStage,       // имя этапа для журнала
    kReg,         // записать один байт
    kTouch,       // прочитать байт и забыть: так ST выдерживает смену страницы
    kPause,       // выдержка
    kWait,        // ждать, пока байт под маской не станет нужным
    kCheckId,
    kFirmware,    // кусок программы датчика
    kWaitBoot,
    kReadNvm,     // заводская калибровка
    kOffset,
    kXtalk,
    kConfig,
    kSetting,     // настройка через почтовый ящик: прочитать, поправить, записать
    kGo,          // начать измерения
};

enum Stage : uint8_t { kFindStage, kResetStage, kUploadStage, kBootStage, kCalibrationStage, kSetupStage, kRunStage, kStopStage };
constexpr const char* kStageNames[] = {
    "find", "reset", "firmware upload", "boot", "calibration", "setup", "ranging start", "stop",
};

enum Setting : uint8_t {
    kPipeControl,       // одна цель на зону
    kSingleRangeOn,     // на время загрузки ST включает одиночное измерение
    kGlareA,            // фильтр бликов
    kGlareB,
    kDss,               // сколько элементов матрицы складывать в зону
    kZones,             // сетка
    kFrequency,
    kRangingMode,       // непрерывный режим
    kSingleRangeOff,
    kTargetOrder,       // первой отдавать ближайшую цель
    kCheckZones,        // датчик принял сетку
    kOutputList,        // состав кадра
    kOutputConfig,
    kOutputEnables,
    kFrameSize,         // датчик считает кадр такой же длины, что и мы
};

struct SettingInfo {
    uint16_t index;
    uint8_t size;
    bool reads;
    bool writes;
};

constexpr SettingInfo kSettings[] = {
    {0xDB80, 4, false, true},     // kPipeControl
    {0xD964, 4, false, true},     // kSingleRangeOn
    {0xE108, 40, true, true},     // kGlareA
    {0xE108, 40, true, true},     // kGlareB
    {0xAD38, 16, true, true},     // kDss
    {0x5450, 8, true, true},      // kZones
    {0x5458, 4, true, true},      // kFrequency
    {0xAD30, 8, true, true},      // kRangingMode
    {0xD964, 4, false, true},     // kSingleRangeOff
    {0xAE64, 4, true, true},      // kTargetOrder
    {0x5450, 8, true, false},     // kCheckZones
    {0xD980, 48, false, true},    // kOutputList
    {0xD968, 8, false, true},     // kOutputConfig
    {0xD970, 16, false, true},    // kOutputEnables
    {0x5440, 12, true, false},    // kFrameSize
};

constexpr uint8_t kAttempts = 3;            // отказов шины подряд, после которых задание провалено
constexpr uint8_t kAnswerPauseMs = 10;      // между опросами ответа
constexpr uint16_t kAnswerPolls = 200;
constexpr uint8_t kBootPauseMs = 1;
constexpr uint16_t kBootPolls = 500;

constexpr uint16_t kFirmwarePart = 0x8000;    // программа датчика ложится на три страницы

void put_u32(uint8_t* out, uint32_t value) {
    memcpy(out, &value, sizeof(value));
}

}  // namespace

struct SetupStep {
    Op op;
    uint16_t address;
    uint8_t value;
    uint8_t mask;
};

namespace {

constexpr SetupStep reg(uint16_t address, uint8_t value) {
    return {Op::kReg, address, value, 0};
}
constexpr SetupStep page(uint8_t number) {
    return reg(0x7FFF, number);
}
constexpr SetupStep touch() {
    return {Op::kTouch, 0x7FFF, 0, 0};
}
constexpr SetupStep pause(uint8_t ms) {
    return {Op::kPause, 0, ms, 0};
}
constexpr SetupStep wait(uint16_t address, uint8_t mask, uint8_t value) {
    return {Op::kWait, address, value, mask};
}
constexpr SetupStep stage(Stage name) {
    return {Op::kStage, 0, name, 0};
}
constexpr SetupStep setting(Setting name) {
    return {Op::kSetting, 0, name, 0};
}
// value - сторона сетки, 0 - та, что в задании.
constexpr SetupStep action(Op op, uint8_t value = 0) {
    return {op, 0, value, 0};
}

constexpr SetupStep kFindSteps[] = {
    stage(kFindStage), page(0), action(Op::kCheckId), page(2),
};

// Перезапуск датчика, загрузка программы, заводская калибровка и настройки по умолчанию.
constexpr SetupStep kBootSteps[] = {
    stage(kResetStage),
    page(0), reg(0x0009, 0x04), reg(0x000F, 0x40), reg(0x000A, 0x03), touch(), reg(0x000C, 0x01),
    reg(0x0101, 0x00), reg(0x0102, 0x00), reg(0x010A, 0x01), reg(0x4002, 0x01), reg(0x4002, 0x00),
    reg(0x010A, 0x03), reg(0x0103, 0x01), reg(0x000C, 0x00), reg(0x000F, 0x43), pause(1),
    reg(0x000F, 0x40), reg(0x000A, 0x01), pause(100),

    page(0), wait(0x0006, 0xFF, 0x01), reg(0x000E, 0x01), page(2),

    reg(0x0003, 0x0D), page(1), wait(0x0021, 0x10, 0x10), page(0),

    touch(), reg(0x000C, 0x01),

    page(0), reg(0x0101, 0x00), reg(0x0102, 0x00), reg(0x010A, 0x01), reg(0x4002, 0x01), reg(0x4002, 0x00),
    reg(0x010A, 0x03), reg(0x0103, 0x01), reg(0x400F, 0x00), reg(0x021A, 0x43), reg(0x021A, 0x03),
    reg(0x021A, 0x01), reg(0x021A, 0x00), reg(0x0219, 0x00), reg(0x021B, 0x00),

    page(0), touch(), reg(0x000C, 0x00), page(1), reg(0x0020, 0x07), reg(0x0020, 0x06),

    stage(kUploadStage),
    page(0x09), action(Op::kFirmware, 0), page(0x0A), action(Op::kFirmware, 1), page(0x0B),
    action(Op::kFirmware, 2), page(1),

    page(2), reg(0x0003, 0x0D), page(1), wait(0x0021, 0x10, 0x10), page(0), touch(), reg(0x000C, 0x01),

    stage(kBootStage),
    page(0), reg(0x0114, 0x00), reg(0x0115, 0x00), reg(0x0116, 0x42), reg(0x0117, 0x00), reg(0x000B, 0x00),
    touch(), reg(0x000C, 0x00), reg(0x000B, 0x01), action(Op::kWaitBoot), page(2),

    stage(kCalibrationStage),
    action(Op::kReadNvm), action(Op::kOffset, 4), action(Op::kXtalk, 4), action(Op::kConfig),
    setting(kPipeControl), setting(kSingleRangeOn), setting(kGlareA), setting(kGlareB),
};

constexpr SetupStep kTuneSteps[] = {
    stage(kSetupStage),
    setting(kDss), setting(kZones), action(Op::kOffset), action(Op::kXtalk), setting(kFrequency),
    setting(kRangingMode), setting(kSingleRangeOff), setting(kTargetOrder),
};

constexpr SetupStep kRunSteps[] = {
    stage(kRunStage),
    setting(kCheckZones), setting(kOutputList), setting(kOutputConfig), setting(kOutputEnables),
    page(0), reg(0x0009, 0x05), page(2), action(Op::kGo), setting(kFrameSize),
};

constexpr SetupStep kHaltSteps[] = {
    stage(kStopStage),
    page(0), reg(0x0014, 0x00), reg(0x0015, 0x00), reg(0x0009, 0x04), page(2),
};

struct Part {
    const SetupStep* first;
    const SetupStep* last;
};

template <size_t count>
constexpr Part part_of(const SetupStep (&steps)[count]) {
    return {steps, steps + count};
}

constexpr uint8_t kPartsMax = 4;
constexpr Part kNoPart = {nullptr, nullptr};
constexpr Part kStartParts[kPartsMax] = {part_of(kFindSteps), part_of(kBootSteps), part_of(kTuneSteps), part_of(kRunSteps)};
constexpr Part kRetuneParts[kPartsMax] = {part_of(kHaltSteps), part_of(kTuneSteps), part_of(kRunSteps), kNoPart};
constexpr Part kStopParts[kPartsMax] = {part_of(kHaltSteps), kNoPart, kNoPart, kNoPart};

Part part_at(Vl53l5cxSetup::Job job, uint8_t number) {
    if (number >= kPartsMax) {
        return kNoPart;
    }
    switch (job) {
    case Vl53l5cxSetup::Job::kStart:
        return kStartParts[number];
    case Vl53l5cxSetup::Job::kRetune:
        return kRetuneParts[number];
    case Vl53l5cxSetup::Job::kStop:
        return kStopParts[number];
    case Vl53l5cxSetup::Job::kNone:
        break;
    }
    return kNoPart;
}

uint8_t chunk_of(uint16_t left) {
    return left < TofPort::kChunk ? static_cast<uint8_t>(left) : TofPort::kChunk;
}

}  // namespace

void Vl53l5cxSetup::begin(Job job, uint8_t channel, uint8_t side, uint8_t rate_hz, uint8_t* nvm) {
    job_ = job;
    channel_ = channel;
    side_ = side;
    rate_hz_ = rate_hz;
    nvm_ = nvm;
    part_ = 0;
    const Part part = part_at(job_, part_);
    step_ = part.first;
    last_step_ = part.last;
    phase_ = Phase::kPrepare;
    setting_read_ = false;
    waiting_ = false;
    attempts_ = 0;
    stage_ = "";
}

Vl53l5cxSetup::Outcome Vl53l5cxSetup::poll(uint32_t now_ms, bool* used_bus) {
    used_bus_ = false;
    outcome_ = Outcome::kBusy;
    while (job_ != Job::kNone && advance(now_ms)) {
    }
    *used_bus = used_bus_;
    return outcome_;
}

// true - можно идти дальше сразу; false - была операция на шине, идёт выдержка или задание кончилось.
bool Vl53l5cxSetup::advance(uint32_t now_ms) {
    switch (phase_) {
    case Phase::kPrepare:
        return prepare(now_ms);
    case Phase::kSend:
        return send();
    case Phase::kAsk:
        return ask();
    case Phase::kSettle:
        return settle(now_ms);
    case Phase::kReceive:
        return receive();
    case Phase::kComplete:
        return complete();
    }
    return false;
}

bool Vl53l5cxSetup::prepare(uint32_t now_ms) {
    const SetupStep& step = *step_;
    send_left_ = 0;
    ask_size_ = 0;
    receive_size_ = 0;
    const uint8_t side = step.value == 0 ? side_ : step.value;
    switch (step.op) {
    case Op::kStage:
        stage_ = kStageNames[step.value];
        return next_step();
    case Op::kPause:
        return waited(now_ms, step.value) && next_step();
    case Op::kReg:
        work_[0] = step.value;
        queue_send(step.address, work_, 1);
        break;
    case Op::kTouch:
        queue_receive(step.address, 1);
        break;
    case Op::kWait:
        expect(step.address, 1, 0, step.mask, step.value);
        break;
    case Op::kCheckId:
        queue_receive(0x0000, 2);
        break;
    case Op::kFirmware: {
        const uint32_t from = static_cast<uint32_t>(step.value) * kFirmwarePart;
        const uint32_t left = sizeof(vl53l5cx::kFirmware) - from;
        queue_send(0x0000, &vl53l5cx::kFirmware[from],
                   left < kFirmwarePart ? static_cast<uint16_t>(left) : kFirmwarePart);
        break;
    }
    case Op::kWaitBoot:
        expect(0x0006, 2, 0, 0x81, 0);
        break;
    case Op::kReadNvm:
        queue_send(static_cast<uint16_t>(vl53l5cx::kMailEnd + 1 - sizeof(vl53l5cx::kGetNvmCommand)),
                   vl53l5cx::kGetNvmCommand, sizeof(vl53l5cx::kGetNvmCommand));
        expect(vl53l5cx::kMailStatus, 4, 0, 0xFF, 0x02);
        queue_receive(vl53l5cx::kMailData, vl53l5cx::kNvmSize);
        break;
    case Op::kOffset:
        vl53l5cx::build_offset(nvm_, side, work_);
        queue_send(0x2E18, work_, vl53l5cx::kOffsetSize);
        expect(vl53l5cx::kMailStatus, 4, 1, 0xFF, 0x03);
        break;
    case Op::kXtalk:
        vl53l5cx::build_xtalk(vl53l5cx::kDefaultXtalk, side, work_);
        queue_send(0x2CF8, work_, vl53l5cx::kXtalkSize);
        expect(vl53l5cx::kMailStatus, 4, 1, 0xFF, 0x03);
        break;
    case Op::kConfig:
        queue_send(0x2C34, vl53l5cx::kDefaultConfiguration, sizeof(vl53l5cx::kDefaultConfiguration));
        expect(vl53l5cx::kMailStatus, 4, 1, 0xFF, 0x03);
        break;
    case Op::kSetting: {
        const SettingInfo& info = kSettings[step.value];
        setting_read_ = false;
        if (info.reads) {
            queue_send(static_cast<uint16_t>(vl53l5cx::kMailEnd + 1 - vl53l5cx::kDciOverhead), work_,
                       vl53l5cx::build_dci_read(info.index, info.size, work_));
            expect(vl53l5cx::kMailStatus, 4, 1, 0xFF, 0x03);
            queue_receive(vl53l5cx::kMailData, info.size + vl53l5cx::kDciOverhead);
        } else {
            memset(&work_[4], 0, info.size);
            apply_setting(step.value, &work_[4]);
            queue_setting_write();
        }
        break;
    }
    case Op::kGo: {
        static constexpr uint8_t kGoCommand[4] = {0x00, 0x03, 0x00, 0x00};
        queue_send(static_cast<uint16_t>(vl53l5cx::kMailEnd + 1 - sizeof(kGoCommand)), kGoCommand, sizeof(kGoCommand));
        expect(vl53l5cx::kMailStatus, 4, 1, 0xFF, 0x03);
        break;
    }
    }
    phase_ = send_left_ > 0 ? Phase::kSend : (ask_size_ > 0 ? Phase::kAsk : Phase::kReceive);
    return true;
}

bool Vl53l5cxSetup::send() {
    const uint8_t size = chunk_of(send_left_);
    if (passed(port_.write(channel_, send_address_, send_from_, size))) {
        send_address_ = static_cast<uint16_t>(send_address_ + size);
        send_from_ += size;
        send_left_ = static_cast<uint16_t>(send_left_ - size);
        if (send_left_ == 0) {
            phase_ = ask_size_ > 0 ? Phase::kAsk : Phase::kComplete;
        }
    }
    return false;
}

bool Vl53l5cxSetup::ask() {
    if (passed(port_.read(channel_, ask_address_, reply_, ask_size_))) {
        phase_ = Phase::kSettle;
    }
    return false;
}

// Ответ смотрим после выдержки, как ST: она же отделяет готовый ответ от следующей команды.
bool Vl53l5cxSetup::settle(uint32_t now_ms) {
    const bool boot = step_->op == Op::kWaitBoot;
    if (!waited(now_ms, boot ? kBootPauseMs : kAnswerPauseMs)) {
        return false;
    }
    // При запуске программы бит 80 значит «код в 0007»: отказ - только ненулевой код, нулевой ST принимает.
    const bool refused = boot ? (reply_[0] & 0x80) != 0 && reply_[1] != 0 : (ask_size_ == 4 && reply_[2] >= 0x7F);
    if (refused) {
        return finish(Outcome::kFailed);
    }
    const bool ready = boot ? (reply_[0] & ask_mask_) != 0 : (reply_[ask_index_] & ask_mask_) == ask_value_;
    if (ready) {
        phase_ = receive_size_ > 0 ? Phase::kReceive : Phase::kComplete;
        return true;
    }
    if (++polls_ >= (boot ? kBootPolls : kAnswerPolls)) {
        return finish(Outcome::kFailed);
    }
    phase_ = Phase::kAsk;
    return true;
}

bool Vl53l5cxSetup::receive() {
    const uint8_t size = chunk_of(static_cast<uint16_t>(receive_size_ - received_));
    const uint16_t address = static_cast<uint16_t>(receive_address_ + received_);
    if (passed(port_.read(channel_, address, &work_[received_], size))) {
        received_ = static_cast<uint16_t>(received_ + size);
        if (received_ == receive_size_) {
            phase_ = Phase::kComplete;
        }
    }
    return false;
}

bool Vl53l5cxSetup::complete() {
    if (step_->op == Op::kCheckId) {
        chip_id_ = work_[0];
        chip_revision_ = work_[1];
        if (chip_id_ != vl53l5cx::kChipId || chip_revision_ != vl53l5cx::kChipRevision) {
            return finish(Outcome::kWrongChip);
        }
    } else if (step_->op == Op::kReadNvm) {
        memcpy(nvm_, work_, vl53l5cx::kOffsetSize);
    } else if (step_->op == Op::kSetting && kSettings[step_->value].reads && !setting_read_) {
        const SettingInfo& info = kSettings[step_->value];
        vl53l5cx::swap_words(work_, info.size + vl53l5cx::kDciOverhead);
        if (!apply_setting(step_->value, &work_[4])) {
            return finish(Outcome::kFailed);
        }
        if (info.writes) {
            setting_read_ = true;
            receive_size_ = 0;
            queue_setting_write();
            phase_ = Phase::kSend;
            return true;
        }
    }
    return next_step();
}

bool Vl53l5cxSetup::next_step() {
    phase_ = Phase::kPrepare;
    ++step_;
    if (step_ != last_step_) {
        return true;
    }
    const Part part = part_at(job_, ++part_);
    if (part.first == nullptr) {
        return finish(Outcome::kDone);
    }
    step_ = part.first;
    last_step_ = part.last;
    return true;
}

bool Vl53l5cxSetup::finish(Outcome outcome) {
    outcome_ = outcome;
    job_ = Job::kNone;
    return false;
}

// Итог операции на шине. Отказ датчика повторяем той же операцией. Отказ мультиплексора отдаём наверх,
// шаг не меняется: после сброса мультиплексора продолжим с него же.
bool Vl53l5cxSetup::passed(BusResult result) {
    used_bus_ = true;
    if (result == BusResult::kOk) {
        attempts_ = 0;
        return true;
    }
    if (result == BusResult::kMuxFailed) {
        outcome_ = Outcome::kMuxFailed;
        return false;
    }
    if (++attempts_ >= kAttempts) {
        finish(stage_ == kStageNames[kFindStage] ? Outcome::kNotFound : Outcome::kFailed);
    }
    return false;
}

// Выдержка не короче ms: отметку ставит первый проход после операции на шине, и миллисекунда,
// на которой она поставлена, не считается.
bool Vl53l5cxSetup::waited(uint32_t now_ms, uint8_t ms) {
    if (!waiting_) {
        waiting_ = true;
        wait_from_ms_ = now_ms;
    }
    if (now_ms - wait_from_ms_ <= ms) {
        return false;
    }
    waiting_ = false;
    return true;
}

void Vl53l5cxSetup::queue_send(uint16_t address, const uint8_t* data, uint16_t size) {
    send_address_ = address;
    send_from_ = data;
    send_left_ = size;
}

void Vl53l5cxSetup::expect(uint16_t address, uint8_t size, uint8_t index, uint8_t mask, uint8_t value) {
    ask_address_ = address;
    ask_size_ = size;
    ask_index_ = index;
    ask_mask_ = mask;
    ask_value_ = value;
    polls_ = 0;
}

void Vl53l5cxSetup::queue_receive(uint16_t address, uint16_t size) {
    receive_address_ = address;
    receive_size_ = size;
    received_ = 0;
}

// Содержимое настройки уже лежит в work_ + 4. Посылка кончается последним байтом ящика: он её и запускает.
void Vl53l5cxSetup::queue_setting_write() {
    const SettingInfo& info = kSettings[step_->value];
    const uint16_t size = vl53l5cx::build_dci_write(info.index, info.size, work_);
    queue_send(static_cast<uint16_t>(vl53l5cx::kMailEnd + 1 - size), work_, size);
    expect(vl53l5cx::kMailStatus, 4, 1, 0xFF, 0x03);
}

// Вписать настройку в её блок; у читаемых в data лежит то, что вернул датчик. false - датчик ответил не то.
bool Vl53l5cxSetup::apply_setting(uint8_t name, uint8_t* data) const {
    const bool fine = side_ == 8;
    switch (name) {
    case kPipeControl:
        data[0] = 1;
        data[2] = 1;
        break;
    case kSingleRangeOn:
        put_u32(data, 1);
        break;
    case kGlareA:
        data[0x26] = 1;
        break;
    case kGlareB:
        data[0x25] = 1;
        break;
    case kDss:
        data[4] = data[6] = fine ? 16 : 64;
        data[9] = fine ? 1 : 4;
        break;
    case kZones:
        data[0] = data[1] = side_;
        data[4] = data[5] = static_cast<uint8_t>(32 / side_);
        break;
    case kFrequency:
        data[1] = rate_hz_;
        break;
    case kRangingMode:
        data[1] = 1;
        data[3] = 3;
        break;
    case kSingleRangeOff:
        break;    // четыре нуля
    case kTargetOrder:
        data[0] = 1;
        break;
    case kCheckZones:
        return data[0] * data[1] == side_ * side_;
    case kOutputList: {
        uint32_t list[vl53l5cx::kOutputBlocks];
        vl53l5cx::output_list(side_, list);
        memcpy(data, list, sizeof(list));
        break;
    }
    case kOutputConfig:
        put_u32(data, vl53l5cx::frame_size(side_));
        put_u32(&data[4], vl53l5cx::kOutputBlocks + 1);
        break;
    case kOutputEnables:
        put_u32(data, vl53l5cx::kOutputEnables);
        put_u32(&data[12], 0xC0000000);
        break;
    case kFrameSize: {
        uint16_t size;
        memcpy(&size, &data[8], sizeof(size));
        return size == vl53l5cx::frame_size(side_);
    }
    }
    return true;
}

}  // namespace drivers
