// Приложение платы датчиков: опрос, автоматика кулеров, телеметрия и команды.
#pragma once

#include <Arduino.h>
#include <Wire.h>

#include "app/battery_model.h"
#include "app/fan_policy.h"
#include "app/hub_state.h"
#include "app/link.h"
#include "app/power_board.h"
#include "app/settled_level.h"
#include "app/simulation.h"
#include "board/yd_rp2040_hub.h"
#include "drivers/aht30.h"
#include "drivers/analog.h"
#include "drivers/fans.h"
#include "drivers/hx711.h"
#include "drivers/i2c_mux.h"
#include "drivers/sgp40.h"
#include "drivers/status_led.h"
#include "drivers/tof_bank.h"
#include "drivers/water.h"
#include "proto/rsh_codec.h"
#include "proto/rsh_messages.h"

namespace app {

class Hub : public LinkHandler {
public:
    Hub();

    void begin();
    void loop();

    void on_frame(Link& link, const rsh::Frame& frame) override;
    void on_text(Link& link, const char* line) override;
    void on_connect(Link& link) override;

private:
    // Поток телеметрии с настраиваемым периодом.
    struct Stream {
        rsh::Msg type;
        uint16_t period_ms;
        uint32_t due_ms;
    };

    static constexpr uint8_t kLinkCount = 2;
    static constexpr uint8_t kStreamCount = 6;

    // --- опрос и расчёты ---
    void probe_hub(uint32_t now_ms);
    void sample_real(uint32_t now_ms);
    void sample_temp_bus(uint32_t now_ms);
    void sample_rangefinders(uint32_t now_ms);
    void update_power(float v12_v, float dock_v, float battery_v, float current_a, bool current_valid, bool valid);
    void poll_power_board(uint32_t now_ms);
    void poll_hazards(uint32_t now_ms);
    void update_load(int32_t raw, bool present);
    void control_fans(uint32_t now_ms);
    void apply_duty(uint8_t fan, uint8_t duty);
    int16_t control_temp(uint8_t sensor_mask) const;
    void set_simulation(bool enabled, uint8_t speed);
    void check_user_key(uint32_t now_ms);
    void update_led(uint32_t now_ms);
    bool any_host_alive(uint32_t now_ms) const;

    // --- телеметрия ---
    void send_telemetry(uint32_t now_ms);
    void hurry(rsh::Msg type, uint32_t now_ms);
    void broadcast(rsh::FrameWriter& frame, uint32_t now_ms);
    void send_info(Link& link);
    void send_status(uint8_t link_index, uint32_t now_ms);
    void fill_temps(rsh::FrameWriter& frame) const;
    void fill_fans(rsh::FrameWriter& frame) const;
    void fill_power(rsh::FrameWriter& frame) const;
    void fill_load(rsh::FrameWriter& frame) const;
    void fill_hazard(rsh::FrameWriter& frame) const;
    void send_tof(uint32_t now_ms);
    void send_text_status(Link& link, uint32_t now_ms);
    void report_rangefinder(const drivers::TofEvent& event);
    void log(uint8_t level, const char* format, ...);
    uint16_t status_flags() const;

    // --- команды ---
    rsh::AckStatus execute(const rsh::Frame& frame);
    void send_ack(Link& link, const rsh::Frame& frame, rsh::AckStatus status);
    rsh::AckStatus command_set_fan(uint8_t fan, uint8_t mode, uint8_t duty);
    rsh::AckStatus command_set_tof(uint8_t mask, uint8_t side, uint8_t rate_hz);
    rsh::AckStatus command_tare();
    rsh::AckStatus command_power_off(uint8_t seconds);
    void text_reply(Link& link, const char* format, ...);
    void schedule_reboot(bool to_bootloader);

    Link links_[kLinkCount];
    HubState state_;
    Simulation simulation_;
    SimMeasurements sim_measurements_;

    drivers::Fans fans_;
    drivers::Analog analog_;
    drivers::I2cMux temp_mux_;
    drivers::I2cMux tof_mux_;
    drivers::Aht30Bank temp_sensors_;
    drivers::Sgp40 gas_sensor_;
    drivers::WaterSensors water_sensors_;
    drivers::TofBank tof_sensors_;
    drivers::Hx711 scale_;
    drivers::StatusLed led_;

    FanCurve curves_[rsh::kFanCount];
    DockDetector dock_detector_;
    SettledLevel estop_line_;
    PowerOff power_off_;
    Stream streams_[kStreamCount];

    int32_t tare_offset_ = 0;
    int32_t counts_per_kg_ = 420000;
    int32_t load_filtered_raw_ = 0;

    // Время текущего прохода основного цикла. Все интервалы считаются от него: если обработчик
    // команды возьмёт millis() сам, отметка окажется позже «сейчас» и разность уйдёт в миллиарды.
    uint32_t now_ms_ = 0;
    uint32_t last_analog_ms_ = 0;
    uint32_t last_power_ms_ = 0;
    uint32_t last_sim_ms_ = 0;
    uint32_t last_second_ms_ = 0;
    uint32_t last_probe_ms_ = 0;
    uint32_t last_host_ms_ = 0;
    uint32_t info_due_ms_ = 0;
    uint32_t reboot_at_ms_ = 0;
    uint32_t key_down_since_ms_ = 0;
    uint32_t loop_started_us_ = 0;
    uint32_t loop_max_us_ = 0;
    uint16_t status_errors_ = 0;                 // ошибки, ушедшие в последний Status
    uint16_t reported_tx_dropped_[kLinkCount] = {};
    uint16_t reported_rx_errors_[kLinkCount] = {};
    uint8_t stall_seconds_[rsh::kFanCount] = {};
    uint8_t reset_reason_ = 0;
    bool reboot_to_bootloader_ = false;
    bool power_changed_ = false;
    bool status_changed_ = false;      // грибок, «снимаем питание» или вода: хост узнаёт сразу
    bool water_changed_ = false;
    bool led_manual_ = false;
    bool key_handled_ = false;
    bool key_seen_released_ = false;   // кнопку видели отпущенной: вывод не прижат к земле с включения
    bool temp_mux_ok_ = false;
    bool tof_mux_ok_ = false;
};

}  // namespace app
