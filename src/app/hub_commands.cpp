// Команды хоста: двоичные кадры и текстовые строки для человека за терминалом.
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/hub.h"
#include "version.h"

namespace app {

namespace {

constexpr uint16_t kMinPeriodMs = 20;
constexpr uint32_t kRebootDelayMs = 200;   // успеть отдать ответ на команду
constexpr uint8_t kTofRateMax4x4 = 60;     // быстрее датчик VL53L5CX не меряет
constexpr uint8_t kTofRateMax8x8 = 15;

// Режет строку по пробелам на месте. Возвращает число слов.
uint8_t split_words(char* line, char* words[], uint8_t capacity) {
    uint8_t count = 0;
    char* cursor = line;
    while (*cursor != '\0' && count < capacity) {
        while (*cursor == ' ') {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        words[count++] = cursor;
        while (*cursor != '\0' && *cursor != ' ') {
            *cursor = static_cast<char>(tolower(static_cast<unsigned char>(*cursor)));
            ++cursor;
        }
        if (*cursor == ' ') {
            *cursor++ = '\0';
        }
    }
    return count;
}

bool is_word(const char* word, const char* first, const char* second = nullptr) {
    return strcmp(word, first) == 0 || (second != nullptr && strcmp(word, second) == 0);
}

}  // namespace

void Hub::text_reply(Link& link, const char* format, ...) {
    char text[420];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(text, sizeof(text), format, arguments);
    va_end(arguments);
    link.print_line(text);
}

void Hub::schedule_reboot(bool to_bootloader) {
    reboot_to_bootloader_ = to_bootloader;
    reboot_at_ms_ = now_ms_ + kRebootDelayMs;
    if (reboot_at_ms_ == 0) {
        reboot_at_ms_ = 1;
    }
}

void Hub::on_connect(Link& link) {
    text_reply(link, "robot_sensor_hub %d.%d.%d, protocol %d. Binary link; type 'help' for text commands.",
               FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, rsh::kProtocolVersion);
}

void Hub::send_ack(Link& link, const rsh::Frame& frame, rsh::AckStatus status) {
    rsh::FrameWriter ack(static_cast<uint8_t>(rsh::Msg::kAck), 0);
    ack.u8(frame.type);
    ack.u8(frame.seq);
    ack.u8(static_cast<uint8_t>(status));
    link.send(ack);
}

void Hub::on_frame(Link& link, const rsh::Frame& frame) {
    if (frame.type < 0x80) {
        return;   // это не команда: чужой кадр или эхо
    }
    if (frame.type == static_cast<uint8_t>(rsh::Cmd::kHeartbeat)) {
        return;   // «хост жив» уже отмечено линией, отвечать не нужно
    }
    const rsh::AckStatus status = execute(frame);
    send_ack(link, frame, status);
    if (status == rsh::AckStatus::kOk && frame.type == static_cast<uint8_t>(rsh::Cmd::kGetInfo)) {
        send_info(link);
    }
}

rsh::AckStatus Hub::command_set_fan(uint8_t fan, uint8_t mode, uint8_t duty) {
    if ((fan >= rsh::kFanCount && fan != 0xFF) || mode > 1) {
        return rsh::AckStatus::kBadValue;
    }
    for (uint8_t index = 0; index < rsh::kFanCount; ++index) {
        if (fan != 0xFF && fan != index) {
            continue;
        }
        state_.fans[index].automatic = (mode == 0);
        if (mode == 1) {
            state_.fans[index].failsafe = false;
            apply_duty(index, duty);
        }
    }
    last_host_ms_ = now_ms_;
    return rsh::AckStatus::kOk;
}

rsh::AckStatus Hub::command_set_tof(uint8_t mask, uint8_t side, uint8_t rate_hz) {
    if (mask != 0) {
        const uint8_t rate_max = side == 8 ? kTofRateMax8x8 : kTofRateMax4x4;
        if ((side != 4 && side != 8) || rate_hz == 0 || rate_hz > rate_max) {
            return rsh::AckStatus::kBadValue;
        }
        if (!state_.simulation && !tof_mux_ok_) {
            return rsh::AckStatus::kUnavailable;   // дальномеры стоят за мультиплексором, а он не отвечает
        }
        state_.tof_side = side;
        state_.tof_rate_hz = rate_hz;
    }
    state_.tof_mask = mask;
    for (uint8_t sensor = 0; sensor < rsh::kTofSensors; ++sensor) {
        if (!(mask & (1u << sensor))) {
            state_.tof[sensor] = TofGrid();
        }
    }
    if (!state_.simulation) {
        tof_sensors_.request(mask, state_.tof_side, state_.tof_rate_hz);
    }
    return rsh::AckStatus::kOk;
}

rsh::AckStatus Hub::command_tare() {
    if (!state_.load.present) {
        return rsh::AckStatus::kUnavailable;
    }
    tare_offset_ = load_filtered_raw_;
    state_.load.tared = true;
    return rsh::AckStatus::kOk;
}

// Снять питание со всего робота через seconds секунд; 0 - отменить.
rsh::AckStatus Hub::command_power_off(uint8_t seconds) {
    if (seconds == 0) {
        if (power_off_.pending()) {
            log(1, "power off: cancelled");
        }
        power_off_.cancel();
        return rsh::AckStatus::kOk;
    }
    if (!state_.power_board.seen) {
        return rsh::AckStatus::kUnavailable;   // платы питания не видно: снимать питание некому
    }
    power_off_.schedule(now_ms_, seconds);
    log(2, "power off: in %u s", seconds);
    return rsh::AckStatus::kOk;
}

rsh::AckStatus Hub::execute(const rsh::Frame& frame) {
    rsh::PayloadReader in(frame.payload, frame.length);
    switch (static_cast<rsh::Cmd>(frame.type)) {
        case rsh::Cmd::kGetInfo:
            return in.complete() ? rsh::AckStatus::kOk : rsh::AckStatus::kBadLength;

        case rsh::Cmd::kSetFan: {
            const uint8_t fan = in.u8();
            const uint8_t mode = in.u8();
            const uint8_t duty = in.u8();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            return command_set_fan(fan, mode, duty);
        }

        case rsh::Cmd::kSetFanCurve: {
            const uint8_t fan = in.u8();
            FanCurve curve;
            curve.t_min_c100 = in.i16();
            curve.t_max_c100 = in.i16();
            curve.duty_min = in.u8();
            curve.duty_max = in.u8();
            curve.sensor_mask = in.u8();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if ((fan >= rsh::kFanCount && fan != 0xFF) || !curve_valid(curve)) {
                return rsh::AckStatus::kBadValue;
            }
            for (uint8_t index = 0; index < rsh::kFanCount; ++index) {
                if (fan == 0xFF || fan == index) {
                    curves_[index] = curve;
                }
            }
            return rsh::AckStatus::kOk;
        }

        case rsh::Cmd::kSetPeriod: {
            const uint8_t type = in.u8();
            const uint16_t period_ms = in.u16();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if (period_ms != 0 && period_ms < kMinPeriodMs) {
                return rsh::AckStatus::kBadValue;
            }
            for (Stream& stream : streams_) {
                if (static_cast<uint8_t>(stream.type) == type) {
                    stream.period_ms = period_ms;
                    stream.due_ms = now_ms_;
                    return rsh::AckStatus::kOk;
                }
            }
            return rsh::AckStatus::kBadValue;
        }

        case rsh::Cmd::kTare:
            return in.complete() ? command_tare() : rsh::AckStatus::kBadLength;

        case rsh::Cmd::kSetScale: {
            const int32_t counts_per_kg = in.i32();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if (counts_per_kg == 0) {
                return rsh::AckStatus::kBadValue;
            }
            counts_per_kg_ = counts_per_kg;
            return rsh::AckStatus::kOk;
        }

        case rsh::Cmd::kSetTof: {
            const uint8_t mask = in.u8();
            const uint8_t side = in.u8();
            const uint8_t rate_hz = in.u8();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            return command_set_tof(mask, side, rate_hz);
        }

        case rsh::Cmd::kSetSim: {
            const uint8_t enabled = in.u8();
            const uint8_t speed = in.u8();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if (enabled > 1) {
                return rsh::AckStatus::kBadValue;
            }
            set_simulation(enabled == 1, speed);
            return rsh::AckStatus::kOk;
        }

        case rsh::Cmd::kSetLed: {
            const uint8_t mode = in.u8();
            const uint8_t red = in.u8();
            const uint8_t green = in.u8();
            const uint8_t blue = in.u8();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if (mode > 1) {
                return rsh::AckStatus::kBadValue;
            }
            led_manual_ = (mode == 1);
            led_.set_manual_color(red, green, blue);
            return rsh::AckStatus::kOk;
        }

        case rsh::Cmd::kReboot: {
            const uint8_t target = in.u8();
            const uint16_t key = in.u16();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if (target > 1 || key != rsh::kRebootKey) {
                return rsh::AckStatus::kBadValue;
            }
            schedule_reboot(target == 1);
            return rsh::AckStatus::kOk;
        }

        case rsh::Cmd::kPowerOff: {
            const uint8_t seconds = in.u8();
            const uint16_t key = in.u16();
            if (!in.complete()) {
                return rsh::AckStatus::kBadLength;
            }
            if (key != rsh::kPowerOffKey) {
                return rsh::AckStatus::kBadValue;
            }
            return command_power_off(seconds);
        }

        case rsh::Cmd::kHeartbeat:
            return rsh::AckStatus::kOk;
    }
    return rsh::AckStatus::kUnknownCommand;
}

void Hub::on_text(Link& link, const char* line) {
    char buffer[rsh::kMaxTextLine + 1];
    strncpy(buffer, line, sizeof(buffer) - 1);
    buffer[sizeof(buffer) - 1] = '\0';
    char* words[5] = {};
    const uint8_t count = split_words(buffer, words, 5);
    if (count == 0) {
        return;
    }
    const char* command = words[0];

    if (is_word(command, "help", "?")) {
        text_reply(link, "commands: info | text | bin | sim on|off [speed 1..60] | fan <0|1|all> <0..100|auto> | "
                         "tof <mask hex> [4|8] [hz] | tare | adc | poweroff <seconds 1..255>|cancel | reboot | "
                         "boot (UF2 loader)");
    } else if (is_word(command, "info")) {
        text_reply(link, "robot_sensor_hub %d.%d.%d protocol %d build %08lx board YD-RP2040 for %s, %s%s",
                   FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, rsh::kProtocolVersion,
                   static_cast<unsigned long>(FW_BUILD_ID), board::kBoardName,
                   state_.hub_present ? "in hub" : "bare module", state_.simulation ? ", SIMULATION" : "");
    } else if (is_word(command, "text")) {
        link.set_text_mode(true);
        text_reply(link, "text mode: one status line per second; 'bin' returns to binary frames");
    } else if (is_word(command, "bin")) {
        text_reply(link, "binary mode");
        link.set_text_mode(false);
    } else if (is_word(command, "sim") && count >= 2) {
        const bool enable = is_word(words[1], "on", "1");
        if (!enable && !is_word(words[1], "off", "0")) {
            text_reply(link, "usage: sim on|off [speed 1..60]");
            return;
        }
        const long speed = count >= 3 ? strtol(words[2], nullptr, 10) : 0;
        set_simulation(enable, static_cast<uint8_t>(speed < 0 || speed > 60 ? 0 : speed));
        text_reply(link, "simulation %s, speed x%u", state_.simulation ? "on" : "off", simulation_.speed());
    } else if (is_word(command, "fan") && count >= 3) {
        const uint8_t fan = is_word(words[1], "all") ? 0xFF : static_cast<uint8_t>(strtol(words[1], nullptr, 10));
        rsh::AckStatus status;
        if (is_word(words[2], "auto")) {
            status = command_set_fan(fan, 0, 0);
        } else {
            long percent = strtol(words[2], nullptr, 10);
            percent = percent < 0 ? 0 : (percent > 100 ? 100 : percent);
            status = command_set_fan(fan, 1, static_cast<uint8_t>((percent * 255 + 50) / 100));
        }
        text_reply(link, status == rsh::AckStatus::kOk ? "ok" : "usage: fan <0|1|all> <0..100|auto>");
    } else if (is_word(command, "tof") && count >= 2) {
        const uint8_t mask = static_cast<uint8_t>(strtol(words[1], nullptr, 16));
        const uint8_t side = count >= 3 ? static_cast<uint8_t>(strtol(words[2], nullptr, 10)) : 4;
        const uint8_t rate = count >= 4 ? static_cast<uint8_t>(strtol(words[3], nullptr, 10)) : 5;
        const rsh::AckStatus status = command_set_tof(mask, side, rate);
        if (status == rsh::AckStatus::kUnavailable) {
            text_reply(link, "rangefinders: their I2C multiplexer does not answer");
        } else {
            text_reply(link, status == rsh::AckStatus::kOk ? "ok" : "usage: tof <mask hex> [4|8] [hz 1..60, 8x8 up to 15]");
        }
    } else if (is_word(command, "tare")) {
        text_reply(link, command_tare() == rsh::AckStatus::kOk ? "ok" : "no load cell");
    } else if (is_word(command, "adc")) {
        const drivers::AdcCounts counts = analog_.read_counts();
        text_reply(link, "adc counts 0..4095: dock=%u battery=%u current=%u v12=%u chip=%u; reference %s", counts.dock,
                   counts.battery, counts.current, counts.v12, counts.chip,
                   analog_.reference_ok() ? "ok" : "MISSING - solder the VREF jumper on the module");
    } else if (is_word(command, "poweroff") && count >= 2) {
        const long seconds = is_word(words[1], "cancel") ? 0 : strtol(words[1], nullptr, 10);
        if (seconds < 0 || seconds > 255 || (seconds == 0 && !is_word(words[1], "cancel"))) {
            text_reply(link, "usage: poweroff <seconds 1..255>|cancel");
        } else if (command_power_off(static_cast<uint8_t>(seconds)) == rsh::AckStatus::kOk) {
            text_reply(link, "ok");
        } else {
            text_reply(link, "no power board: battery and 12 V are not seen");
        }
    } else if (is_word(command, "reboot")) {
        text_reply(link, "rebooting");
        schedule_reboot(false);
    } else if (is_word(command, "boot")) {
        text_reply(link, "rebooting to UF2 loader: drive RPI-RP2 will appear");
        schedule_reboot(true);
    } else {
        text_reply(link, "unknown command '%s'; type 'help'", command);
    }
}

}  // namespace app
