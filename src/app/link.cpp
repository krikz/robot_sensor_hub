#include "app/link.h"

namespace app {

bool Link::port_open() const {
    return is_open_ == nullptr || is_open_();
}

bool Link::host_alive(uint32_t now_ms) const {
    if (text_mode_) {
        return true;
    }
    return ever_heard_ && (now_ms - last_valid_rx_ms_) < kHostTimeoutMs;
}

size_t Link::queue_free() const {
    return kQueueSize - queue_count_;
}

bool Link::enqueue(const uint8_t* data, size_t length) {
    if (length > queue_free()) {
        ++tx_dropped_;
        return false;
    }
    size_t tail = (queue_head_ + queue_count_) % kQueueSize;
    for (size_t index = 0; index < length; ++index) {
        queue_[tail] = data[index];
        tail = (tail + 1) % kQueueSize;
    }
    queue_count_ += length;
    return true;
}

bool Link::send(rsh::FrameWriter& frame) {
    uint8_t encoded[rsh::kMaxEncoded];
    frame.set_seq(tx_seq_);
    const size_t length = frame.encode(encoded);
    if (length == 0) {
        ++tx_dropped_;
        return false;
    }
    if (!enqueue(encoded, length)) {
        return false;
    }
    ++tx_seq_;
    return true;
}

void Link::print_line(const char* text) {
    static const uint8_t kEnding[3] = {'\r', '\n', 0};
    const size_t length = strlen(text);
    if (length + sizeof(kEnding) > queue_free()) {
        ++tx_dropped_;
        return;
    }
    enqueue(reinterpret_cast<const uint8_t*>(text), length);
    enqueue(kEnding, sizeof(kEnding));
}

void Link::pump() {
    while (queue_count_ > 0) {
        const int room = port_.availableForWrite();
        if (room <= 0) {
            return;
        }
        // Кусок до конца кольца или до заполнения порта - что меньше.
        size_t chunk = kQueueSize - queue_head_;
        if (chunk > queue_count_) {
            chunk = queue_count_;
        }
        if (chunk > static_cast<size_t>(room)) {
            chunk = static_cast<size_t>(room);
        }
        const size_t written = port_.write(queue_ + queue_head_, chunk);
        if (written == 0) {
            return;
        }
        queue_head_ = (queue_head_ + written) % kQueueSize;
        queue_count_ -= written;
    }
}

void Link::poll(uint32_t now_ms, LinkHandler& handler) {
    const bool open = port_open();
    if (open && !was_open_) {
        handler.on_connect(*this);
    }
    if (!open && was_open_) {
        // Хост закрыл порт: недосланное никому не нужно, текстовый сеанс окончен.
        queue_head_ = 0;
        queue_count_ = 0;
        text_mode_ = false;
        ever_heard_ = false;
    }
    was_open_ = open;

    // За один заход разбираем ограниченное число байт, чтобы поток с хоста не занял весь цикл.
    for (int budget = 256; budget > 0 && port_.available() > 0; --budget) {
        const int byte = port_.read();
        if (byte < 0) {
            break;
        }
        last_byte_ms_ = now_ms;
        switch (reader_.feed(static_cast<uint8_t>(byte))) {
            case rsh::FrameReader::Event::kFrame:
                last_valid_rx_ms_ = now_ms;
                ever_heard_ = true;
                text_mode_ = false;   // хост заговорил кадрами - человеку отвечать больше не надо
                handler.on_frame(*this, reader_.frame());
                break;
            case rsh::FrameReader::Event::kTextLine:
                handler.on_text(*this, reader_.text());
                break;
            case rsh::FrameReader::Event::kError:
                ++rx_errors_;
                break;
            case rsh::FrameReader::Event::kNone:
                break;
        }
    }
    if (reader_.has_partial_data() && (now_ms - last_byte_ms_) > kStaleBinaryMs) {
        reader_.drop_stale_binary();
    }

    if (open) {
        pump();
    }
}

}  // namespace app
