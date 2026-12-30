// Плата сенсор-хаба с модулем YD-RP2040: выводы и коэффициенты.
// Имена цепей - как в схеме kicad/sensor_hub_rp2040 (гнёзда модуля, вывод -> GPIO).
//
// Флаг SENSOR_HUB_BOARD_V1 (окружение yd_rp2040_v1) - сборка под старую плату SENSOR_HUB v1.0: модуль
// припаян проводами на место ESP32 с теми же номерами GPIO, схема распайки - docs/sensor_hub_v1.md.
// На той плате ШИМ кулеров идёт с вывода модуля напрямую, а дальномеров и входов АЦП
// (12 В, док, батарея, ток) нет.
#pragma once

#include <stdint.h>

#include "proto/rsh_messages.h"

namespace board {

#if defined(SENSOR_HUB_BOARD_V1)
constexpr rsh::Board kBoardId = rsh::Board::kSensorHubV1;
constexpr const char* kBoardName = "SENSOR_HUB v1.0";
// Вход PWM кулера соединён с выводом модуля напрямую: высокий уровень на GPIO - это 100 %.
constexpr bool kFanPwmInverted = false;
// Второй шины I2C с мультиплексором дальномеров нет.
constexpr bool kHasTofBus = false;
// Делителей на GP26..GP29 нет, входы висят в воздухе: показания АЦП - мусор, «док» и батарея не измеряются.
constexpr bool kHasPowerInputs = false;
// Плата питания РОББОКСа к этой плате не подключается: её проводов здесь нет.
constexpr bool kHasPowerBoard = false;
// Разъёмов под датчики воды и газа тоже нет.
constexpr bool kHasHazardSensors = false;
#else
constexpr rsh::Board kBoardId = rsh::Board::kYdRp2040Hub;
constexpr const char* kBoardName = "hub v2.0";
constexpr bool kFanPwmInverted = true;
constexpr bool kHasTofBus = true;
constexpr bool kHasPowerInputs = true;
constexpr bool kHasPowerBoard = true;
constexpr bool kHasHazardSensors = true;
#endif

// --- Кулеры (разъёмы «Кулер 0», «Кулер 1») ---
// Плата v2.0: ШИМ идёт на затвор BSS138, сток тянет вывод PWM кулера к земле: высокий уровень на GPIO -
// это 0 % на кулере. Пока модуль в сбросе, транзистор закрыт и кулер крутится на 100 %.
// Плата v1.0: вывод соединён со входом PWM кулера напрямую; в сбросе вывод отпущен, и подтяжка
// внутри кулера даёт те же 100 %.
constexpr uint8_t kFanPwmPin[2] = {2, 0};    // /FAN0_PWM, /FAN1_PWM
constexpr uint8_t kFanTachPin[2] = {3, 1};   // /FAN0_TACH, /FAN1_TACH (через BSS138, подтяжка 10k к 3V3)
constexpr uint32_t kFanPwmHz = 25000;        // частота из спецификации 4-выводных кулеров
constexpr uint8_t kFanPulsesPerRev = 2;
constexpr uint32_t kFanTachMinPeriodUs = 1000;   // короче не бывает: 30 000 об/мин; остальное - дребезг

// --- Свободный разъём «ПОРТ» ---
constexpr uint8_t kExpPins[2] = {4, 5};      // /EXP_GP4, /EXP_GP5 через 220 Ом

// --- Весы HX711 (разъём «Весы») ---
constexpr uint8_t kHxDataPin = 6;            // /HX_DT через BSS138, подтяжка 10k
constexpr uint8_t kHxClockPin = 7;           // /HX_SCK через 220 Ом

// --- UART (разъём «UART») - Serial2 в arduino-pico ---
constexpr uint8_t kUartTxPin = 8;            // /UART_TX
constexpr uint8_t kUartRxPin = 9;            // /UART_RX через BSS138
constexpr uint32_t kUartBaud = 115200;

// --- Мультиплексоры I2C TCA9548A, оба по адресу 0x70 на своих шинах ---
constexpr uint8_t kMuxAddress = 0x70;
constexpr uint8_t kTempMuxResetPin = 10;     // /MUXT_RST, активный ноль, подтяжка 10k
constexpr uint8_t kTofMuxResetPin = 11;      // /MUXF_RST
constexpr uint8_t kTempSdaPin = 12;          // /I2C0_SDA - датчики температуры
constexpr uint8_t kTempSclPin = 13;          // /I2C0_SCL
constexpr uint8_t kTofSdaPin = 14;           // /I2C1_SDA - дальномеры
constexpr uint8_t kTofSclPin = 15;           // /I2C1_SCL
constexpr uint32_t kTempBusHz = 100000;
constexpr uint32_t kTofBusHz = 400000;
constexpr uint8_t kAht30Address = 0x38;
constexpr uint8_t kTofAddress = 0x29;        // VL53L5CX, заводской адрес: у каждого датчика свой канал

// --- Плата питания РОББОКСа (выводы «IO16» и «IO17») ---
constexpr uint8_t kPowerOffPin = 16;         // «выключись»: высокий уровень зажигает оптопару на плате питания
constexpr uint8_t kEstopPin = 17;            // цепь аварийного грибка: 3,1 В - не нажат, 0 - нажат или обрыв
constexpr uint16_t kEstopSettleMs = 20;

// --- Датчики воды и газа ---
constexpr uint8_t kWaterPin[2] = {18, 19};   // разъёмы «IO18» и «IO19»: дорожки датчика - между s и «-»
constexpr uint8_t kGasAddress = 0x59;        // SGP40
constexpr uint8_t kGasChannel = 2;           // порт J3, рядом с датчиком температуры батареи

// --- Свободные выводы «GPIO свободного назначения» ---
constexpr uint8_t kFreePins[3] = {20, 21, 22};

// --- На самом модуле YD-RP2040 ---
constexpr uint8_t kRgbLedPin = 23;           // WS2812
constexpr uint8_t kUserKeyPin = 24;          // кнопка USR, замыкает на землю
constexpr uint8_t kBlueLedPin = 25;

// --- АЦП (12 бит, опора 3,3 В) ---
constexpr uint8_t kDockAdcPin = 26;          // /DOCK_ADC
constexpr uint8_t kBatteryAdcPin = 27;       // /BAT_ADC
constexpr uint8_t kCurrentAdcPin = 28;       // /ISENSE_ADC
constexpr uint8_t kV12AdcPin = 29;           // /V12_ADC
constexpr float kAdcReferenceMv = 3300.0f;
constexpr float kAdcFullScale = 4095.0f;

// Док и батарея: разностный усилитель MCP6002, 1 МОм на входах и 56 кОм в обратной связи.
// Плата питания ставит в каждый провод ещё по 10 кОм, чтобы замкнувший провод ничего не сжёг.
// Усиление 0,0554: 42 В дают 2,33 В на входе АЦП, предел измерения 59 В.
constexpr float kHighVoltageGain = 56.0f / (1000.0f + 10.0f);
// Клемма 12 В: делитель 100 кОм / 20 кОм.
constexpr float kV12Divider = 20.0f / (100.0f + 20.0f);
// Датчик тока (разъём «ТОК», выход 0..5 В): делитель 10 кОм / 20 кОм.
constexpr float kCurrentDivider = 20.0f / (10.0f + 20.0f);
// ACS712-20A: ноль на половине питания, 100 мВ на ампер. Другой датчик - поменять два числа.
constexpr float kCurrentZeroMv = 2500.0f;
constexpr float kCurrentMvPerAmp = 100.0f;

// --- Пороги ---
constexpr uint16_t kV12OkMv = 9000;          // ниже - считаем, что 12 В на клемме нет
constexpr uint16_t kDockPresentMv = 20000;   // на контактах дока появилось напряжение зарядки
constexpr uint8_t kBatteryCells = 10;        // батарея гироскутера 10S: 30..42 В

}  // namespace board
