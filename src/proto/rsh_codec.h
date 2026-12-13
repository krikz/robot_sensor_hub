// Кадрирование канала «плата датчиков - хост»: COBS + CRC-16/CCITT-FALSE.
//
// Кадр в линии:  COBS( тип | номер | данные | CRC16 младшим байтом вперёд )  0x00
// Ноль встречается только как разделитель, поэтому приёмник встаёт на границу кадра
// с любого места потока. Описание сообщений - docs/protocol.md и rsh_messages.h.
//
// Файл не зависит от Arduino: его же собирают тесты на хосте.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace rsh {

constexpr size_t kMaxPayload = 240;              // данные одного сообщения
constexpr size_t kHeaderSize = 2;                // тип, номер
constexpr size_t kCrcSize = 2;
constexpr size_t kMaxRaw = kHeaderSize + kMaxPayload + kCrcSize;   // 244 < 254: всегда один блок COBS
constexpr size_t kMaxEncoded = kMaxRaw + 2;      // байт кода COBS и разделитель
constexpr size_t kMaxTextLine = 80;              // строка текстовой команды

// CRC-16/CCITT-FALSE: полином 0x1021, начальное значение 0xFFFF, без отражений.
// Контрольное значение для "123456789" - 0x29B1.
inline uint16_t crc16_ccitt(const uint8_t* data, size_t length, uint16_t crc = 0xFFFF) {
    for (size_t index = 0; index < length; ++index) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[index]) << 8);
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x8000) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

// COBS без завершающего нуля. out вмещает length + length / 254 + 1 байт.
inline size_t cobs_encode(const uint8_t* in, size_t length, uint8_t* out) {
    size_t read = 0;
    size_t write = 1;
    size_t code_index = 0;
    uint8_t code = 1;
    while (read < length) {
        if (in[read] == 0) {
            out[code_index] = code;
            code = 1;
            code_index = write++;
            ++read;
        } else {
            out[write++] = in[read++];
            if (++code == 0xFF) {
                out[code_index] = code;
                code = 1;
                code_index = write++;
            }
        }
    }
    out[code_index] = code;
    return write;
}

// Обратное преобразование. Возвращает длину или 0, если блок испорчен.
inline size_t cobs_decode(const uint8_t* in, size_t length, uint8_t* out, size_t capacity) {
    size_t read = 0;
    size_t write = 0;
    while (read < length) {
        const uint8_t code = in[read++];
        if (code == 0) {
            return 0;
        }
        const size_t count = static_cast<size_t>(code) - 1u;
        if (read + count > length || write + count > capacity) {
            return 0;
        }
        for (size_t index = 0; index < count; ++index) {
            const uint8_t byte = in[read++];
            if (byte == 0) {
                return 0;
            }
            out[write++] = byte;
        }
        if (code != 0xFF && read < length) {
            if (write >= capacity) {
                return 0;
            }
            out[write++] = 0;
        }
    }
    return write;
}

// Сборка одного кадра: поля пишутся младшим байтом вперёд.
class FrameWriter {
public:
    FrameWriter(uint8_t type, uint8_t seq) {
        raw_[0] = type;
        raw_[1] = seq;
    }

    void u8(uint8_t value) {
        if (size_ + 1 > kHeaderSize + kMaxPayload) {
            overflow_ = true;
            return;
        }
        raw_[size_++] = value;
    }

    void u16(uint16_t value) {
        u8(static_cast<uint8_t>(value & 0xFF));
        u8(static_cast<uint8_t>(value >> 8));
    }

    void i16(int16_t value) { u16(static_cast<uint16_t>(value)); }

    void u32(uint32_t value) {
        u16(static_cast<uint16_t>(value & 0xFFFF));
        u16(static_cast<uint16_t>(value >> 16));
    }

    void i32(int32_t value) { u32(static_cast<uint32_t>(value)); }

    void bytes(const uint8_t* data, size_t length) {
        for (size_t index = 0; index < length; ++index) {
            u8(data[index]);
        }
    }

    void set_seq(uint8_t seq) { raw_[1] = seq; }
    uint8_t type() const { return raw_[0]; }
    bool ok() const { return !overflow_; }

    // Дописывает CRC и кодирует в out (не меньше kMaxEncoded). Возвращает длину вместе
    // с завершающим нулём; 0 - данные не поместились. Можно вызывать повторно (другой номер).
    size_t encode(uint8_t* out) const {
        if (overflow_) {
            return 0;
        }
        uint8_t raw[kMaxRaw];
        memcpy(raw, raw_, size_);
        const uint16_t crc = crc16_ccitt(raw, size_);
        raw[size_] = static_cast<uint8_t>(crc & 0xFF);
        raw[size_ + 1] = static_cast<uint8_t>(crc >> 8);
        const size_t encoded = cobs_encode(raw, size_ + kCrcSize, out);
        out[encoded] = 0;
        return encoded + 1;
    }

private:
    uint8_t raw_[kMaxRaw] = {};
    size_t size_ = kHeaderSize;
    bool overflow_ = false;
};

// Разбор полей принятого кадра. Выход за границу не читает память, а ставит признак ошибки.
class PayloadReader {
public:
    PayloadReader(const uint8_t* data, size_t length) : data_(data), length_(length) {}

    uint8_t u8() {
        if (offset_ + 1 > length_) {
            failed_ = true;
            return 0;
        }
        return data_[offset_++];
    }

    uint16_t u16() {
        const uint16_t low = u8();
        const uint16_t high = u8();
        return static_cast<uint16_t>(low | (high << 8));
    }

    int16_t i16() { return static_cast<int16_t>(u16()); }

    uint32_t u32() {
        const uint32_t low = u16();
        const uint32_t high = u16();
        return low | (high << 16);
    }

    int32_t i32() { return static_cast<int32_t>(u32()); }

    size_t remaining() const { return length_ - offset_; }
    // Верно, когда прочитано ровно всё и без выхода за границу.
    bool complete() const { return !failed_ && offset_ == length_; }
    bool failed() const { return failed_; }

private:
    const uint8_t* data_;
    size_t length_;
    size_t offset_ = 0;
    bool failed_ = false;
};

struct Frame {
    uint8_t type = 0;
    uint8_t seq = 0;
    const uint8_t* payload = nullptr;
    size_t length = 0;
};

// Приёмник потока: двоичные кадры и, для человека за терминалом, текстовые строки.
//
// Строка - это только печатные символы ASCII до перевода строки. Второй байт любого
// двоичного кадра от хоста - тип команды, он не меньше 0x80, поэтому кадр строкой не
// считается, даже если в нём встретился байт 0x0A или 0x0D.
class FrameReader {
public:
    enum class Event { kNone, kFrame, kTextLine, kError };

    Event feed(uint8_t byte) {
        if (byte == 0) {
            return finish_frame();
        }
        const bool newline = (byte == '\n' || byte == '\r');
        if (lone_newline_) {
            if (newline || is_printable(byte)) {
                // В буфере лежал хвост прошлой строки (CR LF), а не начало кадра.
                reset();
            } else {
                // Кадр, у которого байт кода COBS совпал с переводом строки.
                lone_newline_ = false;
            }
        }
        if (newline) {
            if (count_ == 0) {
                buffer_[count_++] = byte;
                printable_ = false;
                lone_newline_ = true;
                return Event::kNone;
            }
            if (printable_) {
                return finish_text();
            }
        }
        if (count_ >= sizeof(buffer_)) {
            overflow_ = true;
            return Event::kNone;
        }
        if (!is_printable(byte)) {
            printable_ = false;
        }
        buffer_[count_++] = byte;
        return Event::kNone;
    }

    // Сброс недособранного двоичного кадра после паузы в линии; набор строки руками не трогает.
    void drop_stale_binary() {
        if (count_ > 0 && !printable_) {
            reset();
        }
    }

    const Frame& frame() const { return frame_; }
    const char* text() const { return text_; }
    bool has_partial_data() const { return count_ > 0; }

private:
    static bool is_printable(uint8_t byte) { return byte >= 0x20 && byte <= 0x7E; }

    void reset() {
        count_ = 0;
        printable_ = true;
        overflow_ = false;
        lone_newline_ = false;
    }

    Event finish_frame() {
        if (count_ == 0 || lone_newline_) {
            reset();
            return Event::kNone;
        }
        const bool overflow = overflow_;
        const size_t count = count_;
        reset();
        if (overflow) {
            return Event::kError;
        }
        const size_t raw = cobs_decode(buffer_, count, raw_, sizeof(raw_));
        if (raw < kHeaderSize + kCrcSize) {
            return Event::kError;
        }
        const uint16_t expected = static_cast<uint16_t>(raw_[raw - 2] | (raw_[raw - 1] << 8));
        if (crc16_ccitt(raw_, raw - kCrcSize) != expected) {
            return Event::kError;
        }
        frame_.type = raw_[0];
        frame_.seq = raw_[1];
        frame_.payload = raw_ + kHeaderSize;
        frame_.length = raw - kHeaderSize - kCrcSize;
        return Event::kFrame;
    }

    Event finish_text() {
        const size_t length = count_ < kMaxTextLine ? count_ : kMaxTextLine;
        const bool overflow = overflow_;
        memcpy(text_, buffer_, length);
        text_[length] = '\0';
        reset();
        return overflow ? Event::kError : Event::kTextLine;
    }

    uint8_t buffer_[kMaxEncoded] = {};
    uint8_t raw_[kMaxRaw] = {};
    char text_[kMaxTextLine + 1] = {};
    Frame frame_;
    size_t count_ = 0;
    bool printable_ = true;
    bool overflow_ = false;
    bool lone_newline_ = false;
};

}  // namespace rsh
