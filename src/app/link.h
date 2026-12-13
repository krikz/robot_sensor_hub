// Одна линия связи с хостом: USB CDC или UART. Приём кадров и строк, очередь на передачу.
//
// Ни чтение, ни запись не ждут: в порт уходит столько, сколько он берёт сразу, остальное лежит
// в кольцевом буфере. Кадр, которому не хватило места, отбрасывается целиком и считается.
#pragma once

#include <Arduino.h>
#include <stdint.h>

#include "proto/rsh_codec.h"

namespace app {

class Link;

class LinkHandler {
public:
    virtual ~LinkHandler() = default;
    virtual void on_frame(Link& link, const rsh::Frame& frame) = 0;
    virtual void on_text(Link& link, const char* line) = 0;
    virtual void on_connect(Link& link) = 0;
};

class Link {
public:
    enum class Kind : uint8_t { kUsb, kUart };

    // is_open - открыт ли порт на той стороне (DTR для USB); nullptr - открыт всегда (UART).
    Link(Stream& port, Kind kind, const char* name, bool (*is_open)() = nullptr)
        : port_(port), kind_(kind), name_(name), is_open_(is_open) {}

    void poll(uint32_t now_ms, LinkHandler& handler);

    // Кадр получает очередной номер этой линии и встаёт в очередь. false - места нет.
    bool send(rsh::FrameWriter& frame);
    // Строка для человека за терминалом. В линию уходит "текст\r\n" и нулевой байт: по нему
    // хост отделяет строку от соседних кадров, а терминал его не показывает.
    void print_line(const char* text);

    // По линии недавно пришёл верный кадр, или человек включил текстовый режим.
    bool host_alive(uint32_t now_ms) const;
    bool text_mode() const { return text_mode_; }
    void set_text_mode(bool enabled) { text_mode_ = enabled; }

    uint16_t tx_dropped() const { return tx_dropped_; }
    uint16_t rx_errors() const { return rx_errors_; }
    const char* name() const { return name_; }
    Kind kind() const { return kind_; }

    static constexpr uint32_t kHostTimeoutMs = 3000;

private:
    bool port_open() const;
    void pump();
    bool enqueue(const uint8_t* data, size_t length);
    size_t queue_free() const;

    static constexpr size_t kQueueSize = 2048;
    static constexpr uint32_t kStaleBinaryMs = 200;

    Stream& port_;
    Kind kind_;
    const char* name_;
    bool (*is_open_)();
    rsh::FrameReader reader_;
    uint8_t queue_[kQueueSize] = {};
    size_t queue_head_ = 0;   // откуда забирать
    size_t queue_count_ = 0;
    uint8_t tx_seq_ = 0;
    uint16_t tx_dropped_ = 0;
    uint16_t rx_errors_ = 0;
    uint32_t last_valid_rx_ms_ = 0;
    uint32_t last_byte_ms_ = 0;
    bool ever_heard_ = false;
    bool text_mode_ = false;
    bool was_open_ = false;
};

}  // namespace app
