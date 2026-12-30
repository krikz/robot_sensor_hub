// Сообщения канала «плата датчиков - хост», версия протокола 1.
// Полное описание полей и частот - docs/protocol.md; зеркало для хоста - host/rsh/messages.py.
// Все поля - младшим байтом вперёд, без выравнивания.
#pragma once

#include <stdint.h>

namespace rsh {

constexpr uint8_t kProtocolVersion = 1;

// Плата -> хост: 0x01..0x7F.
enum class Msg : uint8_t {
    kInfo = 0x01,    // кто на связи: версии, возможности, номер кристалла
    kStatus = 0x02,  // 1 Гц: время работы, признаки, ошибки
    kTemps = 0x03,   // 1 Гц: 8 датчиков температуры и влажности
    kFans = 0x04,    // 2 Гц: обороты и заполнение двух кулеров
    kPower = 0x05,   // 2 Гц и сразу при смене «в доке / заряжаемся»
    kLoad = 0x06,    // 2 Гц: весы
    kTof = 0x07,     // по готовности: один дальномер, сетка расстояний
    kHazard = 0x08,  // 1 Гц и сразу при смене воды: вода на дне корпуса, газ у батареи
    kLog = 0x0E,     // строка журнала прошивки
    kAck = 0x0F,     // ответ на команду
};

// Хост -> плата: 0x80..0xFF. Старший бит обязателен - по нему приёмник отличает кадр от текста.
enum class Cmd : uint8_t {
    kGetInfo = 0x80,      // без данных; в ответ Ack и Info
    kHeartbeat = 0x81,    // без данных и без ответа: «хост жив»
    kSetFan = 0x82,       // u8 кулер (0, 1, 0xFF - оба), u8 режим (0 авто, 1 вручную), u8 заполнение 0..255
    kSetFanCurve = 0x83,  // u8 кулер, i16 t_min, i16 t_max (0,01 °C), u8 заполнение при t_min, u8 при t_max, u8 маска датчиков
    kSetPeriod = 0x84,    // u8 поток (тип сообщения), u16 период, мс (0 - выключить)
    kTare = 0x85,         // без данных: ноль весов
    kSetScale = 0x86,     // i32 отсчётов на килограмм
    kSetTof = 0x87,       // u8 маска дальномеров, u8 зон на сторону (4 или 8), u8 частота, Гц
    kSetSim = 0x88,       // u8 включить, u8 ускорение времени (0 - не менять)
    kSetLed = 0x89,       // u8 режим (0 - состояние платы, 1 - цвет хоста), u8 r, u8 g, u8 b
    kReboot = 0x8A,       // u8 цель (0 - перезапуск, 1 - загрузчик UF2), u16 ключ 0xB007
    kPowerOff = 0x8B,     // u8 через сколько секунд снять питание со всего робота (0 - отменить), u16 ключ 0x0FF0
};

enum class AckStatus : uint8_t {
    kOk = 0,
    kUnknownCommand = 1,
    kBadLength = 2,
    kBadValue = 3,
    kUnavailable = 4,   // на этой плате такого нет (например, дальномеры без питания 12 В)
};

enum class Board : uint8_t {
    kUnknown = 0,
    kYdRp2040Hub = 1,   // плата сенсор-хаба v2.0 с модулем YD-RP2040
    kSensorHubV1 = 2,   // старая плата SENSOR_HUB v1.0, модуль YD-RP2040 на проводах вместо ESP32
};

// Info.capabilities
namespace cap {
constexpr uint16_t kTemps = 1u << 0;
constexpr uint16_t kFans = 1u << 1;
constexpr uint16_t kPower = 1u << 2;
constexpr uint16_t kLoad = 1u << 3;
constexpr uint16_t kTof = 1u << 4;         // драйвер дальномеров в прошивке есть
constexpr uint16_t kSimulation = 1u << 5;
constexpr uint16_t kStatusLed = 1u << 6;
constexpr uint16_t kPowerBoard = 1u << 7;  // умеет снимать питание и видит грибок, если плата питания подключена
constexpr uint16_t kHazard = 1u << 8;      // читает датчики воды и датчик газа
}  // namespace cap

// Status.flags
namespace flag {
constexpr uint16_t kSimulation = 1u << 0;   // данные датчиков выдуманы прошивкой
constexpr uint16_t kHubPresent = 1u << 1;   // модуль стоит в плате хаба (отвечает мультиплексор I2C)
constexpr uint16_t kV12Ok = 1u << 2;        // на клемме есть 12 В
constexpr uint16_t kFanFailsafe = 1u << 3;  // кулеры в аварийном режиме (нет датчиков или замолчал хост)
constexpr uint16_t kDocked = 1u << 4;
constexpr uint16_t kCharging = 1u << 5;
constexpr uint16_t kTofActive = 1u << 6;    // хотя бы один дальномер выдаёт кадры
constexpr uint16_t kFanManual = 1u << 7;    // хотя бы один кулер управляется хостом
constexpr uint16_t kPowerBoard = 1u << 8;   // видна плата питания: есть и батарея, и 12 В от неё
constexpr uint16_t kEstop = 1u << 9;        // аварийный грибок нажат; без бита 8 всегда ноль
constexpr uint16_t kPowerOff = 1u << 10;    // питание скоро снимут: идёт отсчёт или сигнал
constexpr uint16_t kWater = 1u << 11;       // мокрый хотя бы один датчик воды
}  // namespace flag

// Status.errors
namespace err {
constexpr uint16_t kTempMux = 1u << 0;      // мультиплексор датчиков температуры не отвечает
constexpr uint16_t kTofMux = 1u << 1;       // мультиплексор дальномеров не отвечает
constexpr uint16_t kTempSensor = 1u << 2;   // датчик, который раньше отвечал, пропал
constexpr uint16_t kFan0Stalled = 1u << 3;  // заполнение задано, а оборотов нет
constexpr uint16_t kFan1Stalled = 1u << 4;
constexpr uint16_t kLoadCell = 1u << 5;     // весы были и перестали отвечать
constexpr uint16_t kTxDropped = 1u << 6;    // с прошлого Status отбрасывались кадры: линия не успевает
constexpr uint16_t kRxErrors = 1u << 7;     // с прошлого Status приходили битые кадры
constexpr uint16_t kWatchdogReset = 1u << 8;  // прошлый запуск закончился сторожевым таймером
constexpr uint16_t kAdc = 1u << 9;         // АЦП не работает: у него нет опорного напряжения
constexpr uint16_t kTofSensor = 1u << 10;  // включённый дальномер не найден, не запустился или замолчал
constexpr uint16_t kPowerOff = 1u << 11;   // просили снять питание, а плата питания не послушалась
constexpr uint16_t kGasSensor = 1u << 12;  // датчик газа отвечал и пропал
}  // namespace err

// Fans: признаки одного кулера
namespace fanflag {
constexpr uint8_t kAuto = 1u << 0;
constexpr uint8_t kStalled = 1u << 1;
constexpr uint8_t kFailsafe = 1u << 2;
}  // namespace fanflag

// Power.flags
namespace powerflag {
constexpr uint8_t kDocked = 1u << 0;
constexpr uint8_t kCharging = 1u << 1;
constexpr uint8_t kV12Ok = 1u << 2;
constexpr uint8_t kValid = 1u << 3;        // измерения настоящие или имитация; 0 - входы АЦП висят в воздухе
constexpr uint8_t kCurrentValid = 1u << 4;  // датчик тока подключён
}  // namespace powerflag

// Load.flags
namespace loadflag {
constexpr uint8_t kPresent = 1u << 0;
constexpr uint8_t kTared = 1u << 1;
}  // namespace loadflag

constexpr int16_t kTempInvalid = 0x7FFF;
constexpr uint8_t kHumidityInvalid = 0xFF;
constexpr uint8_t kSocUnknown = 0xFF;
// Отсчёт датчика газа, когда датчика нет. В чистом воздухе отсчёт около 30 000, газ его снижает.
constexpr uint16_t kGasNone = 0xFFFF;
constexpr uint16_t kRebootKey = 0xB007;
constexpr uint16_t kPowerOffKey = 0x0FF0;

constexpr uint8_t kTempChannels = 8;
constexpr uint8_t kFanCount = 2;
constexpr uint8_t kTofSensors = 8;
constexpr uint8_t kWaterSensors = 2;
constexpr uint8_t kTofMaxZones = 64;
// Расстояние зоны дальномера, когда числа нет.
constexpr uint16_t kTofNoData = 0;         // измерению нельзя верить
constexpr uint16_t kTofNoTarget = 0xFFFF;  // датчик смотрел, цели в поле зрения нет

}  // namespace rsh
