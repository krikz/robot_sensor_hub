// Телеметрия: сборка кадров и расписание потоков.
#include <pico/unique_id.h>
#include <stdarg.h>
#include <stdio.h>

#include "app/hub.h"
#include "version.h"

namespace app {

namespace {
constexpr uint32_t kInfoPeriodMs = 10000;
constexpr uint8_t kTofFramesPerLoop = 2;
constexpr uint8_t kTofFlagSimulated = 1u << 0;

// Ближайшая цель дальномера для человека: миллиметры, «far» - целей нет, «--» - данных нет.
int print_nearest(char* out, size_t size, const TofGrid& grid) {
    uint16_t nearest = rsh::kTofNoData;
    for (uint8_t zone = 0; zone < grid.cols * grid.rows; ++zone) {
        const uint16_t distance = grid.dist_mm[zone];
        if (distance != rsh::kTofNoData && (nearest == rsh::kTofNoData || distance < nearest)) {
            nearest = distance;
        }
    }
    if (nearest == rsh::kTofNoData) {
        return snprintf(out, size, "--");
    }
    return nearest == rsh::kTofNoTarget ? snprintf(out, size, "far") : snprintf(out, size, "%u", nearest);
}
}  // namespace

uint16_t Hub::status_flags() const {
    uint16_t flags = 0;
    if (state_.simulation) {
        flags |= rsh::flag::kSimulation;
    }
    if (state_.hub_present) {
        flags |= rsh::flag::kHubPresent;
    }
    if (state_.power.v12_ok) {
        flags |= rsh::flag::kV12Ok;
    }
    if (state_.power.docked) {
        flags |= rsh::flag::kDocked;
    }
    if (state_.power.charging) {
        flags |= rsh::flag::kCharging;
    }
    if (state_.simulation ? state_.tof_mask != 0 : (tof_mux_ok_ && tof_sensors_.active())) {
        flags |= rsh::flag::kTofActive;
    }
    if (state_.power_board.seen) {
        flags |= rsh::flag::kPowerBoard;
    }
    if (state_.power_board.estop) {
        flags |= rsh::flag::kEstop;
    }
    if (state_.power_board.power_off) {
        flags |= rsh::flag::kPowerOff;
    }
    if (state_.hazard.water) {
        flags |= rsh::flag::kWater;
    }
    for (const FanState& fan : state_.fans) {
        if (fan.failsafe) {
            flags |= rsh::flag::kFanFailsafe;
        }
        if (!fan.automatic) {
            flags |= rsh::flag::kFanManual;
        }
    }
    return flags;
}

void Hub::broadcast(rsh::FrameWriter& frame, uint32_t now_ms) {
    for (Link& link : links_) {
        if (link.host_alive(now_ms) && !link.text_mode()) {
            link.send(frame);
        }
    }
}

void Hub::send_info(Link& link) {
    pico_unique_board_id_t unique;
    pico_get_unique_board_id(&unique);

    rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kInfo), 0);
    frame.u8(rsh::kProtocolVersion);
    frame.u8(static_cast<uint8_t>(board::kBoardId));
    frame.u8(FW_VERSION_MAJOR);
    frame.u8(FW_VERSION_MINOR);
    frame.u8(FW_VERSION_PATCH);
    frame.u8(reset_reason_);
    uint16_t capabilities = rsh::cap::kTemps | rsh::cap::kFans | rsh::cap::kLoad | rsh::cap::kSimulation |
                            rsh::cap::kStatusLed;
    if (board::kHasPowerInputs) {
        capabilities |= rsh::cap::kPower;
    }
    if (board::kHasTofBus) {
        capabilities |= rsh::cap::kTof;
    }
    if (board::kHasPowerBoard) {
        capabilities |= rsh::cap::kPowerBoard;
    }
    if (board::kHasHazardSensors) {
        capabilities |= rsh::cap::kHazard;
    }
    frame.u16(capabilities);
    frame.bytes(unique.id, sizeof(unique.id));
    frame.u32(FW_BUILD_ID);
    link.send(frame);
}

void Hub::send_status(uint8_t link_index, uint32_t now_ms) {
    Link& link = links_[link_index];
    uint16_t errors = status_errors_;
    if (link.tx_dropped() != reported_tx_dropped_[link_index]) {
        errors |= rsh::err::kTxDropped;
    }
    if (link.rx_errors() != reported_rx_errors_[link_index]) {
        errors |= rsh::err::kRxErrors;
    }
    reported_tx_dropped_[link_index] = link.tx_dropped();
    reported_rx_errors_[link_index] = link.rx_errors();

    const uint32_t loop_max = loop_max_us_ / 100u;
    rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kStatus), 0);
    frame.u32(now_ms);
    frame.u16(status_flags());
    frame.u16(errors);
    frame.i16(state_.chip_temp_c100);
    frame.u16(loop_max > 65535u ? 65535u : static_cast<uint16_t>(loop_max));
    frame.u16(link.tx_dropped());
    frame.u16(link.rx_errors());
    frame.u8(state_.tof_mask);
    frame.u8(state_.simulation ? simulation_.speed() : 0);
    link.send(frame);
}

void Hub::fill_temps(rsh::FrameWriter& frame) const {
    uint8_t mask = 0;
    for (uint8_t index = 0; index < rsh::kTempChannels; ++index) {
        if (state_.temps[index].present) {
            mask |= static_cast<uint8_t>(1u << index);
        }
    }
    frame.u8(mask);
    for (const TempChannel& channel : state_.temps) {
        frame.i16(channel.present ? channel.temp_c100 : rsh::kTempInvalid);
    }
    for (const TempChannel& channel : state_.temps) {
        frame.u8(channel.present ? channel.rh_half_pct : rsh::kHumidityInvalid);
    }
}

void Hub::fill_fans(rsh::FrameWriter& frame) const {
    for (const FanState& fan : state_.fans) {
        uint8_t flags = 0;
        if (fan.automatic) {
            flags |= rsh::fanflag::kAuto;
        }
        if (fan.stalled) {
            flags |= rsh::fanflag::kStalled;
        }
        if (fan.failsafe) {
            flags |= rsh::fanflag::kFailsafe;
        }
        frame.u16(fan.rpm);
        frame.u8(fan.duty);
        frame.u8(flags);
    }
}

void Hub::fill_power(rsh::FrameWriter& frame) const {
    const PowerState& power = state_.power;
    uint8_t flags = 0;
    if (power.docked) {
        flags |= rsh::powerflag::kDocked;
    }
    if (power.charging) {
        flags |= rsh::powerflag::kCharging;
    }
    if (power.v12_ok) {
        flags |= rsh::powerflag::kV12Ok;
    }
    if (power.valid) {
        flags |= rsh::powerflag::kValid;
    }
    if (power.current_valid) {
        flags |= rsh::powerflag::kCurrentValid;
    }
    frame.u16(power.v12_mv);
    frame.u16(power.dock_mv);
    frame.u16(power.battery_mv);
    frame.i16(power.current_ma);
    frame.u8(power.soc_pct);
    frame.u8(flags);
}

void Hub::fill_load(rsh::FrameWriter& frame) const {
    const LoadState& load = state_.load;
    uint8_t flags = 0;
    if (load.present) {
        flags |= rsh::loadflag::kPresent;
    }
    if (load.tared) {
        flags |= rsh::loadflag::kTared;
    }
    frame.i32(load.raw);
    frame.i32(load.grams_x10);
    frame.u8(flags);
}

void Hub::fill_hazard(rsh::FrameWriter& frame) const {
    frame.u8(state_.hazard.water);
    frame.u16(state_.hazard.gas_raw);
    frame.u16(state_.hazard.gas_heated_s);
}

void Hub::send_tof(uint32_t now_ms) {
    uint8_t sent = 0;
    for (uint8_t sensor = 0; sensor < rsh::kTofSensors && sent < kTofFramesPerLoop; ++sensor) {
        TofGrid& grid = state_.tof[sensor];
        if (!grid.fresh) {
            continue;
        }
        grid.fresh = false;
        rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kTof), 0);
        frame.u8(sensor);
        frame.u8(grid.cols);
        frame.u8(grid.rows);
        frame.u8(state_.simulation ? kTofFlagSimulated : 0);
        const uint8_t zones = static_cast<uint8_t>(grid.cols * grid.rows);
        for (uint8_t zone = 0; zone < zones && zone < rsh::kTofMaxZones; ++zone) {
            frame.u16(grid.dist_mm[zone]);
        }
        broadcast(frame, now_ms);
        ++sent;
    }
}

// Отдать поток в этом же проходе, не дожидаясь расписания; следующий кадр - через полный период.
void Hub::hurry(rsh::Msg type, uint32_t now_ms) {
    for (Stream& stream : streams_) {
        if (stream.type == type) {
            stream.due_ms = now_ms;
        }
    }
}

void Hub::send_telemetry(uint32_t now_ms) {
    if (static_cast<int32_t>(now_ms - info_due_ms_) >= 0) {
        info_due_ms_ = now_ms + kInfoPeriodMs;
        for (Link& link : links_) {
            if (link.host_alive(now_ms) && !link.text_mode()) {
                send_info(link);
            }
        }
    }

    if (status_changed_) {
        status_changed_ = false;
        hurry(rsh::Msg::kStatus, now_ms);
    }
    if (water_changed_) {
        water_changed_ = false;
        hurry(rsh::Msg::kHazard, now_ms);
    }

    for (Stream& stream : streams_) {
        if (stream.period_ms == 0 || static_cast<int32_t>(now_ms - stream.due_ms) < 0) {
            continue;
        }
        stream.due_ms += stream.period_ms;
        if (static_cast<int32_t>(now_ms - stream.due_ms) >= 0) {
            stream.due_ms = now_ms + stream.period_ms;   // отстали больше чем на период - не догоняем пачкой
        }
        switch (stream.type) {
            case rsh::Msg::kStatus: {
                status_errors_ = state_.errors;
                state_.errors = 0;
                for (uint8_t index = 0; index < kLinkCount; ++index) {
                    Link& link = links_[index];
                    if (!link.host_alive(now_ms)) {
                        continue;
                    }
                    if (link.text_mode()) {
                        send_text_status(link, now_ms);
                    } else {
                        send_status(index, now_ms);
                    }
                }
                loop_max_us_ = 0;
                break;
            }
            case rsh::Msg::kTemps: {
                rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kTemps), 0);
                fill_temps(frame);
                broadcast(frame, now_ms);
                break;
            }
            case rsh::Msg::kFans: {
                rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kFans), 0);
                fill_fans(frame);
                broadcast(frame, now_ms);
                break;
            }
            case rsh::Msg::kPower: {
                rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kPower), 0);
                fill_power(frame);
                broadcast(frame, now_ms);
                power_changed_ = false;
                break;
            }
            case rsh::Msg::kLoad: {
                rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kLoad), 0);
                fill_load(frame);
                broadcast(frame, now_ms);
                break;
            }
            case rsh::Msg::kHazard: {
                rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kHazard), 0);
                fill_hazard(frame);
                broadcast(frame, now_ms);
                break;
            }
            default:
                break;
        }
    }

    if (power_changed_) {
        // «Встали в док» и «зарядка началась» хост узнаёт сразу, не дожидаясь расписания.
        power_changed_ = false;
        rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kPower), 0);
        fill_power(frame);
        broadcast(frame, now_ms);
    }

    send_tof(now_ms);
}

void Hub::send_text_status(Link& link, uint32_t now_ms) {
    char line[440];
    int used = snprintf(line, sizeof(line), "t=%lus%s%s T=", static_cast<unsigned long>(now_ms / 1000),
                        state_.simulation ? " SIM" : "", state_.hub_present ? " hub" : " bare");
    for (const TempChannel& channel : state_.temps) {
        if (used >= static_cast<int>(sizeof(line))) {
            break;
        }
        if (channel.present) {
            used += snprintf(line + used, sizeof(line) - used, "%.1f ", channel.temp_c100 / 100.0);
        } else {
            used += snprintf(line + used, sizeof(line) - used, "-- ");
        }
    }
    const PowerState& power = state_.power;
    if (used < static_cast<int>(sizeof(line))) {
        used += snprintf(line + used, sizeof(line) - used,
                         "fan=%u/%u rpm %u/%u%% %s bat=%.2fV %d%% dock=%.2fV docked=%d chg=%d 12V=%.2f I=%.2fA load=%.1fg "
                         "chip=%.1fC err=0x%04X",
                         state_.fans[0].rpm, state_.fans[1].rpm, state_.fans[0].duty * 100u / 255u,
                         state_.fans[1].duty * 100u / 255u,
                         (state_.fans[0].automatic && state_.fans[1].automatic) ? "auto" : "manual",
                         power.battery_mv / 1000.0, power.soc_pct == rsh::kSocUnknown ? -1 : power.soc_pct,
                         power.dock_mv / 1000.0, power.docked ? 1 : 0, power.charging ? 1 : 0, power.v12_mv / 1000.0,
                         power.current_ma / 1000.0, state_.load.grams_x10 / 10.0,
                         state_.chip_temp_c100 == rsh::kTempInvalid ? -99.0 : state_.chip_temp_c100 / 100.0,
                         status_errors_);
    }
    if (state_.power_board.seen && used < static_cast<int>(sizeof(line))) {
        used += snprintf(line + used, sizeof(line) - used, " estop=%s", state_.power_board.estop ? "PRESSED" : "ok");
    }
    if (state_.power_board.power_off && used < static_cast<int>(sizeof(line))) {
        used += snprintf(line + used, sizeof(line) - used, " poweroff=%lus",
                         static_cast<unsigned long>(power_off_.seconds_left(now_ms)));
    }
    for (uint8_t sensor = 0; sensor < rsh::kWaterSensors; ++sensor) {
        if ((state_.hazard.water & (1u << sensor)) && used < static_cast<int>(sizeof(line))) {
            used += snprintf(line + used, sizeof(line) - used, " WATER%u", sensor);
        }
    }
    if (state_.hazard.gas_raw != rsh::kGasNone && used < static_cast<int>(sizeof(line))) {
        used += snprintf(line + used, sizeof(line) - used, " gas=%u", state_.hazard.gas_raw);
    }
    for (uint8_t sensor = 0; sensor < rsh::kTofSensors; ++sensor) {
        if (!(state_.tof_mask & (1u << sensor)) || used + 1 >= static_cast<int>(sizeof(line))) {
            continue;
        }
        used += snprintf(line + used, sizeof(line) - used, " tof%u=", sensor);
        if (used < static_cast<int>(sizeof(line))) {
            used += print_nearest(line + used, sizeof(line) - used, state_.tof[sensor]);
        }
    }
    text_reply(link, "%s", line);
}

// Строка журнала прошивки: живым хостам - кадром Log, человеку за терминалом - текстом.
void Hub::log(uint8_t level, const char* format, ...) {
    char text[160];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(text, sizeof(text), format, arguments);
    va_end(arguments);

    const uint32_t now_ms = now_ms_;
    rsh::FrameWriter frame(static_cast<uint8_t>(rsh::Msg::kLog), 0);
    frame.u8(level);
    frame.bytes(reinterpret_cast<const uint8_t*>(text), strlen(text));
    for (Link& link : links_) {
        if (!link.host_alive(now_ms)) {
            continue;
        }
        if (link.text_mode()) {
            text_reply(link, "[log] %s", text);
        } else {
            link.send(frame);
        }
    }
}

void Hub::report_rangefinder(const drivers::TofEvent& event) {
    using Kind = drivers::TofEvent::Kind;
    switch (event.kind) {
        case Kind::kStarted:
            log(1, "rangefinder %u: %ux%u at %u Hz, started in %lu ms", event.sensor, event.side, event.side,
                event.rate_hz, static_cast<unsigned long>(event.took_ms));
            break;
        case Kind::kNotFound:
            log(2, "rangefinder %u: not found, searching", event.sensor);
            break;
        case Kind::kWrongChip:
            log(2, "rangefinder %u: chip %02X/%02X is not VL53L5CX, not supported", event.sensor, event.chip_id,
                event.chip_revision);
            break;
        case Kind::kStartFailed:
            log(2, "rangefinder %u: start failed at %s, retry in %u s", event.sensor, event.stage, event.retry_s);
            break;
        case Kind::kLost:
            log(2, "rangefinder %u: lost, searching", event.sensor);
            break;
    }
}

}  // namespace app
