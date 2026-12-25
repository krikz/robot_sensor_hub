// VL53L5CX: раскладка данных датчика. Чистые функции - шину не трогают.
//
// Числа и порядок байтов - из драйвера ST (third_party/vl53l5cx_uld). Датчик хранит слова по 4 байта
// старшим вперёд, поэтому всё, что читаем как числа, сначала переставляется (swap_words).
#pragma once

#include <stdint.h>

namespace drivers::vl53l5cx {

constexpr uint8_t kChipId = 0xF0;
constexpr uint8_t kChipRevision = 0x02;

// Почтовый ящик датчика: команда исполняется, когда записан его последний байт.
constexpr uint16_t kMailStatus = 0x2C00;
constexpr uint16_t kMailData = 0x2C04;
constexpr uint16_t kMailEnd = 0x2FFF;

constexpr uint16_t kNvmSize = 492;       // ответ с заводской калибровкой
constexpr uint16_t kOffsetSize = 488;    // из него нужны первые 488 байт
constexpr uint16_t kXtalkSize = 776;
constexpr uint8_t kDciOverhead = 12;     // заголовок 4 байта и хвост 8
constexpr uint16_t kFrameSizeMax = 320;  // кадр сетки 8x8
constexpr uint8_t kZonesMax = 64;

constexpr uint8_t kOutputBlocks = 12;
constexpr uint32_t kOutputEnables = 0x527;    // начало, служебные, число целей, расстояние, состояние

void swap_words(uint8_t* data, uint16_t size);

// Калибровка расстояния и помеха от стекла: в датчике они для сетки 8x8, для 4x4 складываются по четыре зоны.
void build_offset(const uint8_t* nvm, uint8_t side, uint8_t* out);
void build_xtalk(const uint8_t* table, uint8_t side, uint8_t* out);

// Просьба датчику отдать блок настроек. Возвращает длину посылки.
uint16_t build_dci_read(uint16_t index, uint16_t size, uint8_t* packet);
// Посылка с новым содержимым блока. Данные уже лежат в packet + 4, обычным порядком байтов.
uint16_t build_dci_write(uint16_t index, uint16_t size, uint8_t* packet);

// Какие данные датчик кладёт в кадр, и длина кадра с ними.
void output_list(uint8_t side, uint32_t list[kOutputBlocks]);
uint16_t frame_size(uint8_t side);

// Готов ли новый кадр: первые четыре байта памяти датчика и номер прошлого кадра.
bool frame_ready(const uint8_t head[4], uint8_t last_count);
// Разбор кадра. false - кадр рваный (датчик переписал его, пока мы читали) или чужой длины, dist_mm не тронут.
// Содержимое raw после вызова переставлено.
bool parse_frame(uint8_t* raw, uint16_t size, uint8_t side, uint16_t dist_mm[kZonesMax]);
// Расстояние одной зоны в миллиметрах: rsh::kTofNoTarget - цели нет, rsh::kTofNoData - измерению нельзя верить.
uint16_t zone_distance(int16_t quarter_mm, uint8_t status, uint8_t targets);

}  // namespace drivers::vl53l5cx
