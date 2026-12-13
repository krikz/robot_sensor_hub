// Плата сенсор-хаба v2.0 с модулем YD-RP2040: выводы и коэффициенты.
// Имена цепей - как в схеме kicad/sensor_hub_rp2040 (гнёзда модуля, вывод -> GPIO).
#pragma once

#include <stdint.h>

namespace board {

// --- Кулеры (разъёмы «Кулер 0», «Кулер 1») ---
// ШИМ идёт на затвор BSS138, сток тянет вывод PWM кулера к земле: высокий уровень на GPIO -
// это 0 % на кулере. Пока модуль в сбросе, транзистор закрыт и кулер крутится на 100 %.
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

// --- Свободные выводы «GPIO свободного назначения» ---
constexpr uint8_t kFreePins[7] = {16, 17, 18, 19, 20, 21, 22};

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
// Усиление 0,056: 42 В дают 2,35 В на входе АЦП, предел измерения 59 В.
constexpr float kHighVoltageGain = 56.0f / 1000.0f;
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
