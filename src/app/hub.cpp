#include "app/hub.h"

#include <math.h>
#include <pico/time.h>

namespace app {

namespace {

bool usb_port_open() {
    return static_cast<bool>(Serial);
}

constexpr uint32_t kAnalogPeriodMs = 10;
constexpr uint32_t kPowerPeriodMs = 100;
constexpr uint32_t kSimPeriodMs = 20;
constexpr uint32_t kProbePeriodMs = 2000;
constexpr uint32_t kWatchdogMs = 4000;
constexpr uint32_t kKeyHoldMs = 1500;
constexpr uint32_t kIdleSleepUs = 500;
constexpr uint8_t kStallDutyMin = 50;      // ниже кулер вправе стоять
constexpr uint8_t kStallSeconds = 3;
constexpr uint16_t kBatteryPresentMv = 20000;

uint16_t to_millivolts(float volts) {
    if (volts <= 0.0f) {
        return 0;
    }
    const float millivolts = volts * 1000.0f;
    return millivolts >= 65535.0f ? 65535 : static_cast<uint16_t>(lroundf(millivolts));
}

int16_t to_milliamps(float amps) {
    const float milliamps = amps * 1000.0f;
    if (milliamps > 32767.0f) {
        return 32767;
    }
    if (milliamps < -32768.0f) {
        return -32768;
    }
    return static_cast<int16_t>(lroundf(milliamps));
}

}  // namespace

Hub::Hub()
    : links_{Link(Serial, Link::Kind::kUsb, "usb", usb_port_open), Link(Serial2, Link::Kind::kUart, "uart")},
      temp_mux_(Wire, board::kMuxAddress, board::kTempMuxResetPin),
      tof_mux_(Wire1, board::kMuxAddress, board::kTofMuxResetPin),
      temp_sensors_(temp_mux_),
      gas_sensor_(temp_mux_, board::kGasChannel),
      tof_sensors_(tof_mux_),
      dock_detector_(board::kDockPresentMv, board::kDockPresentMv * 3 / 4, 3),
      estop_line_(board::kEstopSettleMs),
      // Потоки разнесены по фазе, чтобы кадры не уходили пачкой в одну миллисекунду.
      streams_{{rsh::Msg::kStatus, 1000, 0},
               {rsh::Msg::kTemps, 1000, 200},
               {rsh::Msg::kFans, 500, 100},
               {rsh::Msg::kPower, 500, 350},
               {rsh::Msg::kLoad, 500, 450},
               {rsh::Msg::kHazard, board::kHasHazardSensors ? 1000 : 0, 600}} {}

void Hub::begin() {
    reset_reason_ = static_cast<uint8_t>(rp2040.getResetReason());
    if (rp2040.getResetReason() == RP2040::WDT_RESET) {
        state_.errors |= rsh::err::kWatchdogReset;
    }

    led_.begin();
    led_.update(0);

    Serial.begin(115200);   // USB CDC: скорость ни на что не влияет
    Serial2.setTX(board::kUartTxPin);
    Serial2.setRX(board::kUartRxPin);
    Serial2.setFIFOSize(256);
    Serial2.begin(board::kUartBaud);

    fans_.begin();
    analog_.begin();
    scale_.begin();
    temp_mux_.begin(board::kTempSdaPin, board::kTempSclPin, board::kTempBusHz);
    if (board::kHasTofBus) {
        tof_mux_.begin(board::kTofSdaPin, board::kTofSclPin, board::kTofBusHz);
    }
    pinMode(board::kUserKeyPin, INPUT_PULLUP);
    if (board::kHasPowerBoard) {
        digitalWrite(board::kPowerOffPin, LOW);   // сначала ноль, потом выход: ни одного лишнего импульса
        pinMode(board::kPowerOffPin, OUTPUT);
        pinMode(board::kEstopPin, INPUT_PULLDOWN);   // оборванный провод - то же, что нажатый грибок
    }
    if (board::kHasHazardSensors) {
        water_sensors_.begin();
    }

    now_ms_ = millis();
    last_probe_ms_ = now_ms_ - kProbePeriodMs;   // первый поиск платы хаба - сразу
    probe_hub(now_ms_);

    rp2040.wdt_begin(kWatchdogMs);
}

void Hub::loop() {
    const uint32_t started_us = micros();
    const uint32_t now_ms = millis();
    now_ms_ = now_ms;
    rp2040.wdt_reset();

    for (Link& link : links_) {
        link.poll(now_ms, *this);
    }
    if (any_host_alive(now_ms)) {
        last_host_ms_ = now_ms;
    }

    if (state_.simulation) {
        if (now_ms - last_sim_ms_ >= kSimPeriodMs) {
            sim_measurements_ = simulation_.step(state_, now_ms - last_sim_ms_);
            last_sim_ms_ = now_ms;
        }
    } else {
        sample_real(now_ms);
    }

    if (now_ms - last_power_ms_ >= kPowerPeriodMs) {
        last_power_ms_ = now_ms;
        if (state_.simulation) {
            update_power(sim_measurements_.v12_v, sim_measurements_.dock_v, sim_measurements_.battery_v,
                         sim_measurements_.current_a, true, true);
            update_load(sim_measurements_.load_raw, true);
        } else {
            // Без опоры АЦП все каналы стоят на 4095: это не 58,9 В на батарее, а «не измеряется».
            // На плате без входов АЦП (v1.0) они висят в воздухе - показывать тоже нечего.
            update_power(analog_.v12_v(), analog_.dock_v(), analog_.battery_v(), analog_.current_a(),
                         analog_.current_sensor_present(),
                         board::kHasPowerInputs && state_.hub_present && analog_.reference_ok());
            update_load(scale_.filtered(), scale_.present(now_ms));
            if (scale_.lost(now_ms)) {
                state_.errors |= rsh::err::kLoadCell;
            }
        }
    }

    poll_power_board(now_ms);
    poll_hazards(now_ms);

    if (now_ms - last_second_ms_ >= 1000) {
        last_second_ms_ = now_ms;
        // Датчик кристалла грубый; значение вне рабочего диапазона микросхемы - это сбой измерения.
        const float chip_c = analog_.chip_temp_c();
        state_.chip_temp_c100 = drivers::Analog::chip_temp_plausible(chip_c)
                                    ? static_cast<int16_t>(lroundf(chip_c * 100.0f))
                                    : rsh::kTempInvalid;
        // В имитации напряжения и температуры выдуманные, АЦП на них не влияет - ошибки нет.
        // Плате без входов АЦП (v1.0) он не нужен: напряжений она не меряет, а температура кристалла
        // без опоры и так уходит хосту как «нет данных».
        if (board::kHasPowerInputs && !analog_.reference_ok() && !state_.simulation) {
            state_.errors |= rsh::err::kAdc;
        }
        control_fans(now_ms);
        if (!state_.simulation && temp_mux_ok_) {
            temp_sensors_.start_cycle(now_ms);
        }
    }

    probe_hub(now_ms);
    check_user_key(now_ms);
    send_telemetry(now_ms);
    update_led(now_ms);

    if (reboot_at_ms_ != 0 && static_cast<int32_t>(now_ms - reboot_at_ms_) >= 0) {
        if (reboot_to_bootloader_) {
            rp2040.rebootToBootloader();
        } else {
            rp2040.reboot();
        }
    }

    const uint32_t took_us = micros() - started_us;
    if (took_us > loop_max_us_) {
        loop_max_us_ = took_us;
    }
    // Передышка между проходами: USB опрашивается раз в миллисекунду, тахометр и UART работают
    // по прерываниям, так что на отклике это не сказывается, а ядро не молотит вхолостую.
    sleep_us(kIdleSleepUs);
}

bool Hub::any_host_alive(uint32_t now_ms) const {
    for (const Link& link : links_) {
        if (link.host_alive(now_ms)) {
            return true;
        }
    }
    return false;
}

// Модуль стоит в плате хаба, если отвечает хотя бы один мультиплексор I2C. Признак
// не снимается до перезапуска: пропавший мультиплексор - это авария, а не «голый модуль».
void Hub::probe_hub(uint32_t now_ms) {
    if (state_.simulation || temp_sensors_.busy() || gas_sensor_.busy()) {
        return;
    }
    if (now_ms - last_probe_ms_ < kProbePeriodMs) {
        return;
    }
    last_probe_ms_ = now_ms;
    temp_mux_ok_ = temp_mux_.probe();
    tof_mux_ok_ = board::kHasTofBus && tof_mux_.probe();
    if (temp_mux_ok_ || tof_mux_ok_) {
        state_.hub_present = true;
    }
    if (!state_.hub_present) {
        return;
    }
    if (!temp_mux_ok_) {
        state_.errors |= rsh::err::kTempMux;
        temp_mux_.hard_reset();
        gas_sensor_.forget();
        for (TempChannel& channel : state_.temps) {
            channel.present = false;
            channel.temp_c100 = rsh::kTempInvalid;
            channel.rh_half_pct = rsh::kHumidityInvalid;
        }
    }
    if (board::kHasTofBus && !tof_mux_ok_) {
        state_.errors |= rsh::err::kTofMux;
        tof_mux_.hard_reset();
        for (TofGrid& grid : state_.tof) {
            grid = TofGrid();
        }
    }
}

void Hub::sample_real(uint32_t now_ms) {
    if (now_ms - last_analog_ms_ >= kAnalogPeriodMs) {
        last_analog_ms_ = now_ms;
        analog_.sample();
    }
    fans_.update(now_ms);
    for (uint8_t fan = 0; fan < rsh::kFanCount; ++fan) {
        state_.fans[fan].rpm = fans_.rpm(fan);
    }
    sample_temp_bus(now_ms);
    scale_.poll(now_ms);
    if (tof_mux_ok_) {
        sample_rangefinders(now_ms);
    }
}

// Шина датчиков температуры: раз в секунду круг по AHT30 и сразу за ним - измерение газа.
void Hub::sample_temp_bus(uint32_t now_ms) {
    if (!temp_sensors_.busy()) {
        gas_sensor_.poll(now_ms);
        return;
    }
    if (!temp_sensors_.poll(now_ms, state_)) {
        return;
    }
    if (temp_sensors_.mux_failed()) {
        state_.errors |= rsh::err::kTempMux;
    } else if (board::kHasHazardSensors) {
        const TempChannel& nearby = state_.temps[board::kGasChannel];
        gas_sensor_.start(nearby.temp_c100, nearby.rh_half_pct);
    }
}

void Hub::sample_rangefinders(uint32_t now_ms) {
    drivers::TofEvent event;
    if (tof_sensors_.poll(now_ms, state_, &event)) {
        report_rangefinder(event);
    }
    if (tof_sensors_.mux_failed()) {
        state_.errors |= rsh::err::kTofMux;
    }
    if (tof_sensors_.fault()) {
        state_.errors |= rsh::err::kTofSensor;
    }
}

void Hub::update_power(float v12_v, float dock_v, float battery_v, float current_a, bool current_valid, bool valid) {
    PowerState& power = state_.power;
    const bool was_docked = power.docked;
    const bool was_charging = power.charging;

    power.valid = valid;
    if (!valid) {
        // Модуль без платы или АЦП без опоры: показывать нечего.
        power = PowerState();
        dock_detector_.force(false);
    } else {
        power.v12_mv = to_millivolts(v12_v);
        power.dock_mv = to_millivolts(dock_v);
        power.battery_mv = to_millivolts(battery_v);
        power.current_valid = current_valid;
        power.current_ma = current_valid ? to_milliamps(current_a) : 0;
        power.v12_ok = power.v12_mv >= board::kV12OkMv;
        power.docked = dock_detector_.update(power.dock_mv);
        power.charging = is_charging(power.docked, power.battery_mv, board::kBatteryCells, power.current_valid, power.current_ma);
        power.soc_pct = power.battery_mv >= kBatteryPresentMv ? soc_from_pack_mv(power.battery_mv, board::kBatteryCells) : rsh::kSocUnknown;
    }
    if (power.docked != was_docked || power.charging != was_charging) {
        power_changed_ = true;
    }
}

// Плата питания: грибок и «снять питание». Вывод «выключись» дёргает только эта функция.
void Hub::poll_power_board(uint32_t now_ms) {
    if (!board::kHasPowerBoard) {
        return;
    }
    const PowerBoardState before = state_.power_board;
    PowerBoardState& power_board = state_.power_board;
    const bool line_closed = estop_line_.update(now_ms, digitalRead(board::kEstopPin) == HIGH);
    // Цепь грибка питается от 12 В этой же платы. Без них ноль на выводе ничего не значит, поэтому
    // о грибке хаб говорит, только когда плату питания видно.
    power_board.seen = state_.power.v12_ok && state_.power.battery_mv >= kBatteryPresentMv;
    power_board.estop = power_board.seen && !state_.simulation && !line_closed;

    switch (power_off_.update(now_ms, state_.power.v12_ok)) {
        case PowerOff::Event::kSignal:
            if (state_.simulation) {
                power_off_.cancel();
                log(1, "power off: simulation, the pin stays low");
            } else {
                log(2, "power off: signal to the power board");
            }
            break;
        case PowerOff::Event::kDone:
            log(1, "power off: done, 12 V is gone");
            break;
        case PowerOff::Event::kFailed:
            log(3, "power off: FAILED, 12 V is still here after %u signals", PowerOff::kAttempts);
            break;
        case PowerOff::Event::kNone:
            break;
    }
    digitalWrite(board::kPowerOffPin, power_off_.signal() ? HIGH : LOW);
    power_board.power_off = power_off_.pending();
    if (power_off_.failed()) {
        state_.errors |= rsh::err::kPowerOff;
    }
    if (power_board.seen != before.seen || power_board.estop != before.estop ||
        power_board.power_off != before.power_off) {
        status_changed_ = true;
    }
}

// Вода на дне корпуса и газ у батареи. Здесь только показания: что с ними делать, решает хост.
void Hub::poll_hazards(uint32_t now_ms) {
    if (!board::kHasHazardSensors) {
        return;
    }
    water_sensors_.poll(now_ms);
    if (state_.simulation) {
        return;   // показания выдуманы, настоящие ждут своей очереди
    }
    HazardState& hazard = state_.hazard;
    const uint8_t water = water_sensors_.mask();
    for (uint8_t sensor = 0; sensor < rsh::kWaterSensors; ++sensor) {
        const uint8_t bit = static_cast<uint8_t>(1u << sensor);
        if ((water ^ hazard.water) & bit) {
            log((water & bit) ? 2 : 1, "water sensor %u: %s", sensor, (water & bit) ? "WET" : "dry");
        }
    }
    if (water != hazard.water) {
        hazard.water = water;
        status_changed_ = true;
        water_changed_ = true;
    }

    const bool had_gas_sensor = hazard.gas_raw != rsh::kGasNone;
    hazard.gas_raw = gas_sensor_.raw();
    hazard.gas_heated_s = gas_sensor_.heated_s(now_ms);
    const bool has_gas_sensor = hazard.gas_raw != rsh::kGasNone;
    if (has_gas_sensor != had_gas_sensor) {
        log(has_gas_sensor ? 1 : 2, "gas sensor: %s", has_gas_sensor ? "found" : "lost");
    }
    if (gas_sensor_.lost()) {
        state_.errors |= rsh::err::kGasSensor;
    }
}

void Hub::update_load(int32_t raw, bool present) {
    LoadState& load = state_.load;
    load.present = present;
    if (!present) {
        load.raw = 0;
        load.grams_x10 = 0;
        return;
    }
    load_filtered_raw_ = raw;
    load.raw = raw;
    const int64_t counts = static_cast<int64_t>(raw) - tare_offset_;
    load.grams_x10 = static_cast<int32_t>(counts * 10000 / counts_per_kg_);
}

// Температура, по которой крутится кулер: самая горячая исправная точка из его маски.
int16_t Hub::control_temp(uint8_t sensor_mask) const {
    int16_t hottest = rsh::kTempInvalid;
    for (uint8_t index = 0; index < rsh::kTempChannels; ++index) {
        const TempChannel& channel = state_.temps[index];
        if (!(sensor_mask & (1u << index)) || !channel.present) {
            continue;
        }
        if (hottest == rsh::kTempInvalid || channel.temp_c100 > hottest) {
            hottest = channel.temp_c100;
        }
    }
    if (hottest == rsh::kTempInvalid && !state_.hub_present && !state_.simulation) {
        // Голый модуль: датчиков нет и быть не может, берём температуру кристалла.
        return state_.chip_temp_c100;
    }
    return hottest;
}

void Hub::apply_duty(uint8_t fan, uint8_t duty) {
    state_.fans[fan].duty = duty;
    // В имитации заполнение «виртуальное»: настоящие кулеры нельзя вести по выдуманной
    // температуре, поэтому на выходе остаются полные обороты.
    fans_.set_duty(fan, state_.simulation ? 255 : duty);
}

void Hub::control_fans(uint32_t now_ms) {
    bool manual = false;
    for (const FanState& fan : state_.fans) {
        manual = manual || !fan.automatic;
    }
    if (manual && (now_ms - last_host_ms_) > kManualTimeoutMs) {
        for (FanState& fan : state_.fans) {
            fan.automatic = true;
        }
        log(2, "host silent for %lu s: fans back to automatic", static_cast<unsigned long>(kManualTimeoutMs / 1000));
    }

    for (uint8_t index = 0; index < rsh::kFanCount; ++index) {
        FanState& fan = state_.fans[index];
        if (fan.automatic) {
            const FanDecision decision = auto_decision(curves_[index], control_temp(curves_[index].sensor_mask), fan.duty);
            fan.failsafe = decision.failsafe;
            apply_duty(index, decision.duty);
        } else {
            fan.failsafe = false;
        }

        const bool should_spin = state_.power.v12_ok && fan.duty >= kStallDutyMin;
        if (should_spin && fan.rpm == 0) {
            if (stall_seconds_[index] < kStallSeconds) {
                ++stall_seconds_[index];
            }
        } else {
            stall_seconds_[index] = 0;
        }
        fan.stalled = stall_seconds_[index] >= kStallSeconds;
        if (fan.stalled) {
            state_.errors |= (index == 0 ? rsh::err::kFan0Stalled : rsh::err::kFan1Stalled);
        }
    }
}

void Hub::set_simulation(bool enabled, uint8_t speed) {
    simulation_.set_speed(speed);
    if (enabled == state_.simulation) {
        return;
    }
    state_.simulation = enabled;
    for (TempChannel& channel : state_.temps) {
        channel = TempChannel();
    }
    for (TofGrid& grid : state_.tof) {
        grid = TofGrid();
    }
    for (FanState& fan : state_.fans) {
        fan.rpm = 0;
    }
    state_.hazard = HazardState();
    dock_detector_.force(false);
    power_off_.cancel();   // отсчёт, начатый на выдуманных данных, не должен снять настоящее питание, и наоборот
    if (enabled) {
        simulation_.reset();
        last_sim_ms_ = now_ms_;
        sim_measurements_ = SimMeasurements();
        state_.tof_mask = 0xFF;
        state_.tof_side = 4;
        state_.tof_rate_hz = 5;
        // Настоящие остановятся, когда имитацию выключат: пока она идёт, шины никто не трогает.
        tof_sensors_.request(0, state_.tof_side, state_.tof_rate_hz);
    } else {
        state_.tof_mask = 0;
        last_probe_ms_ = now_ms_ - kProbePeriodMs;
    }
    for (uint8_t fan = 0; fan < rsh::kFanCount; ++fan) {
        apply_duty(fan, state_.fans[fan].duty);
    }
    log(1, enabled ? "simulation ON: sensor data is synthetic" : "simulation OFF");
}

// Кнопка USR на модуле: долгое нажатие включает и выключает имитацию. Только на голом
// модуле - на плате хаба выдуманные данные случайным нажатием включить нельзя.
void Hub::check_user_key(uint32_t now_ms) {
    const bool pressed = digitalRead(board::kUserKeyPin) == LOW;
    if (!pressed) {
        key_seen_released_ = true;
        key_down_since_ms_ = 0;
        key_handled_ = false;
        return;
    }
    if (!key_seen_released_) {
        return;   // вывод прижат к земле с самого включения - это не нажатие (другой модуль, перемычка)
    }
    if (key_down_since_ms_ == 0) {
        key_down_since_ms_ = now_ms == 0 ? 1 : now_ms;
        return;
    }
    if (!key_handled_ && (now_ms - key_down_since_ms_) >= kKeyHoldMs) {
        key_handled_ = true;
        if (!state_.hub_present) {
            set_simulation(!state_.simulation, 0);
        }
    }
}

void Hub::update_led(uint32_t now_ms) {
    constexpr uint16_t kSoftErrors = rsh::err::kTxDropped | rsh::err::kRxErrors | rsh::err::kWatchdogReset;
    if (led_manual_) {
        led_.set_mode(drivers::LedMode::kManual);
    } else if (now_ms < 300) {
        led_.set_mode(drivers::LedMode::kBoot);
    } else if ((status_errors_ & ~kSoftErrors) || state_.hazard.water) {
        led_.set_mode(drivers::LedMode::kError);
    } else if (state_.simulation) {
        led_.set_mode(drivers::LedMode::kSimulation);
    } else if (any_host_alive(now_ms)) {
        led_.set_mode(drivers::LedMode::kLinked);
    } else {
        led_.set_mode(drivers::LedMode::kIdle);
    }
    led_.update(now_ms);
}

}  // namespace app
