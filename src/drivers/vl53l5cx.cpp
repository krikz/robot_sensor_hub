#include "drivers/vl53l5cx.h"

#include <string.h>

#include "proto/rsh_messages.h"

namespace drivers::vl53l5cx {

namespace {

// Блоки кадра: вид - биты 0..3, число ячеек - 4..15, номер - 16..31.
constexpr uint32_t kBlocks[kOutputBlocks] = {
    0x0000000D,    // начало
    0x54B400C0,    // служебные данные
    0x54C00040,    // общие данные
    0x54D00104,    // засветка
    0x55D00404,    // включённые элементы
    0xDB840401,    // число целей
    0xDBC40404,    // сила отклика
    0xDEC40402,    // разброс
    0xDF440402,    // расстояние
    0xE0440401,    // отражение
    0xE0840401,    // состояние
    0xD85808C0,    // движение
};
constexpr uint16_t kTargetsIndex = 0xDB84;
constexpr uint16_t kDistanceIndex = 0xDF44;
constexpr uint16_t kStatusIndex = 0xE084;

constexpr uint16_t kFrameHeader = 16;
constexpr uint16_t kFrameFooter = 8;

uint8_t block_type(uint32_t block) {
    return static_cast<uint8_t>(block & 0xF);
}

bool per_zone(uint32_t block) {
    return block_type(block) >= 0x1 && block_type(block) < 0xD;
}

uint16_t block_bytes(uint32_t block) {
    const uint16_t cells = static_cast<uint16_t>((block >> 4) & 0xFFF);
    return per_zone(block) ? static_cast<uint16_t>(cells * block_type(block)) : cells;
}

// Из 64 ячеек сетки 8x8 сделать 16 для 4x4: среднее по квадрату 2x2, остальные ячейки - нули.
template <typename Value, typename Sum>
void merge_zones(uint8_t* data) {
    Value cells[64];
    memcpy(cells, data, sizeof(cells));
    for (uint8_t row = 0; row < 4; ++row) {
        for (uint8_t col = 0; col < 4; ++col) {
            const uint8_t at = static_cast<uint8_t>(2 * col + 16 * row);
            const Sum sum = static_cast<Sum>(cells[at]) + cells[at + 1] + cells[at + 8] + cells[at + 9];
            cells[col + 4 * row] = static_cast<Value>(sum / 4);
        }
    }
    memset(&cells[16], 0, 48 * sizeof(Value));
    memcpy(data, cells, sizeof(cells));
}

void put_header(uint16_t index, uint16_t size, uint8_t* packet) {
    packet[0] = static_cast<uint8_t>(index >> 8);
    packet[1] = static_cast<uint8_t>(index & 0xFF);
    packet[2] = static_cast<uint8_t>((size & 0xFF0) >> 4);
    packet[3] = static_cast<uint8_t>((size & 0xF) << 4);
}

}  // namespace

void swap_words(uint8_t* data, uint16_t size) {
    for (uint16_t at = 0; at + 3 < size; at += 4) {
        const uint8_t first = data[at];
        const uint8_t second = data[at + 1];
        data[at] = data[at + 3];
        data[at + 1] = data[at + 2];
        data[at + 2] = second;
        data[at + 3] = first;
    }
}

void build_offset(const uint8_t* nvm, uint8_t side, uint8_t* out) {
    static constexpr uint8_t kGrid4x4[8] = {0x0F, 0x04, 0x04, 0x00, 0x08, 0x10, 0x10, 0x07};
    static constexpr uint8_t kFooter[8] = {0x00, 0x00, 0x00, 0x0F, 0x03, 0x01, 0x01, 0xE4};
    memcpy(out, nvm, kOffsetSize);
    if (side == 4) {
        memcpy(&out[0x10], kGrid4x4, sizeof(kGrid4x4));
        swap_words(out, kOffsetSize);
        merge_zones<uint32_t, uint32_t>(&out[0x3C]);
        merge_zones<int16_t, int32_t>(&out[0x140]);
        swap_words(out, kOffsetSize);
    }
    memmove(out, out + 8, kOffsetSize - 8);
    memcpy(&out[kOffsetSize - 8], kFooter, sizeof(kFooter));
}

void build_xtalk(const uint8_t* table, uint8_t side, uint8_t* out) {
    static constexpr uint8_t kGrid4x4[8] = {0x0F, 0x04, 0x04, 0x17, 0x08, 0x10, 0x10, 0x07};
    static constexpr uint8_t kSpads4x4[8] = {0x00, 0x78, 0x00, 0x08, 0x00, 0x00, 0x00, 0x08};
    static constexpr uint8_t kProfile4x4[4] = {0xA0, 0xFC, 0x01, 0x00};
    memcpy(out, table, kXtalkSize);
    if (side != 4) {
        return;
    }
    memcpy(&out[0x8], kGrid4x4, sizeof(kGrid4x4));
    memcpy(&out[0x20], kSpads4x4, sizeof(kSpads4x4));
    swap_words(out, kXtalkSize);
    merge_zones<uint32_t, uint32_t>(&out[0x34]);
    swap_words(out, kXtalkSize);
    memcpy(&out[0x134], kProfile4x4, sizeof(kProfile4x4));
    memset(&out[0x78], 0, 4);
}

uint16_t build_dci_read(uint16_t index, uint16_t size, uint8_t* packet) {
    static constexpr uint8_t kFooter[8] = {0x00, 0x00, 0x00, 0x0F, 0x00, 0x02, 0x00, 0x08};
    put_header(index, size, packet);
    memcpy(&packet[4], kFooter, sizeof(kFooter));
    return kDciOverhead;
}

uint16_t build_dci_write(uint16_t index, uint16_t size, uint8_t* packet) {
    const uint16_t length = static_cast<uint16_t>(size + 8);
    const uint8_t footer[8] = {0x00, 0x00, 0x00, 0x0F, 0x05, 0x01, static_cast<uint8_t>(length >> 8),
                               static_cast<uint8_t>(length & 0xFF)};
    put_header(index, size, packet);
    swap_words(&packet[4], size);
    memcpy(&packet[4 + size], footer, sizeof(footer));
    return static_cast<uint16_t>(size + kDciOverhead);
}

void output_list(uint8_t side, uint32_t list[kOutputBlocks]) {
    const uint32_t zones = static_cast<uint32_t>(side) * side;
    for (uint8_t i = 0; i < kOutputBlocks; ++i) {
        list[i] = kBlocks[i];
        const bool enabled = (kOutputEnables >> i) & 1u;
        if (enabled && per_zone(kBlocks[i])) {
            list[i] = (kBlocks[i] & ~0xFFF0u) | (zones << 4);
        }
    }
}

uint16_t frame_size(uint8_t side) {
    uint32_t list[kOutputBlocks];
    output_list(side, list);
    uint16_t size = kFrameHeader + kFrameFooter;
    for (uint8_t i = 0; i < kOutputBlocks; ++i) {
        if ((kOutputEnables >> i) & 1u) {
            size = static_cast<uint16_t>(size + 4 + block_bytes(list[i]));
        }
    }
    return size;
}

bool frame_ready(const uint8_t head[4], uint8_t last_count) {
    return head[0] != last_count && head[0] != 0xFF && head[1] == 0x05 && (head[2] & 0x05) == 0x05 &&
           (head[3] & 0x10) == 0x10;
}

uint16_t zone_distance(int16_t quarter_mm, uint8_t status, uint8_t targets) {
    if (targets == 0 || status == 255) {
        return rsh::kTofNoTarget;
    }
    // 5 - верное измерение, 6 и 9 - верное с оговоркой (первый кадр, большой отклик). Остальные ST считает ошибкой.
    if (status != 5 && status != 6 && status != 9) {
        return rsh::kTofNoData;
    }
    const int16_t mm = quarter_mm / 4;
    return mm < 1 ? 1 : static_cast<uint16_t>(mm);
}

bool parse_frame(uint8_t* raw, uint16_t size, uint8_t side, uint16_t dist_mm[kZonesMax]) {
    swap_words(raw, size);
    // Номер кадра стоит в начале и в конце: разошлись - датчик переписал кадр посреди чтения.
    if (raw[8] != raw[size - 4] || raw[9] != raw[size - 3]) {
        return false;
    }
    const uint8_t zones = static_cast<uint8_t>(side * side);
    const uint8_t* targets = nullptr;
    const uint8_t* quarters = nullptr;
    const uint8_t* states = nullptr;
    uint16_t at = kFrameHeader;
    while (at + 4 <= size - kFrameFooter) {
        uint32_t block;
        memcpy(&block, &raw[at], sizeof(block));
        const uint16_t bytes = block_bytes(block);
        // Дальше идёт не блок: разбор ST такой остаток тоже пропускает. Нужные три блока проверены ниже.
        if (at + 4 + bytes > size - kFrameFooter) {
            break;
        }
        const uint8_t* content = &raw[at + 4];
        at = static_cast<uint16_t>(at + 4 + bytes);
        const uint16_t index = static_cast<uint16_t>(block >> 16);
        if (index == kTargetsIndex && bytes == zones) {
            targets = content;
        } else if (index == kDistanceIndex && bytes == 2 * zones) {
            quarters = content;
        } else if (index == kStatusIndex && bytes == zones) {
            states = content;
        }
    }
    if (targets == nullptr || quarters == nullptr || states == nullptr) {
        return false;
    }
    for (uint8_t zone = 0; zone < zones; ++zone) {
        int16_t quarter_mm;
        memcpy(&quarter_mm, &quarters[2 * zone], sizeof(quarter_mm));
        dist_mm[zone] = zone_distance(quarter_mm, states[zone], targets[zone]);
    }
    return true;
}

}  // namespace drivers::vl53l5cx
