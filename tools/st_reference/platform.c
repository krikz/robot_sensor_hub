/*
 * Функции обмена, которые драйвер ST ждёт от того, кто его собирает. Настоящей шины здесь нет: запросы
 * уходят в stdout, ответы приходят в stdin, а отвечает модель датчика (record.mjs).
 *
 *   'W' адрес(2) длина(4) данные  ->  состояние(1)
 *   'R' адрес(2) длина(4)         ->  состояние(1) данные
 *   'D' миллисекунды(4)           ->  состояние(1)
 *   'J' длина(4) текст            ->  без ответа
 *
 * Числа - старшим байтом вперёд.
 */
#include <stdio.h>
#include <stdlib.h>

#include "platform.h"

static void put_bytes(const void *bytes, uint32_t size)
{
    if (fwrite(bytes, 1, size, stdout) != size) {
        exit(2);
    }
}

static void put_number(uint32_t value, uint8_t bytes)
{
    while (bytes > 0) {
        --bytes;
        const uint8_t byte = (uint8_t)(value >> (8 * bytes));
        put_bytes(&byte, 1);
    }
}

static void take_bytes(void *bytes, uint32_t size)
{
    fflush(stdout);
    if (fread(bytes, 1, size, stdin) != size) {
        exit(2);
    }
}

static uint8_t take_status(void)
{
    uint8_t status;

    take_bytes(&status, 1);
    return status;
}

void report(const char *text)
{
    const uint32_t size = (uint32_t)strlen(text);

    put_number('J', 1);
    put_number(size, 4);
    put_bytes(text, size);
    fflush(stdout);
}

uint8_t WrMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size)
{
    (void)p_platform;
    put_number('W', 1);
    put_number(RegisterAddress, 2);
    put_number(size, 4);
    put_bytes(p_values, size);
    return take_status();
}

uint8_t RdMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size)
{
    (void)p_platform;
    put_number('R', 1);
    put_number(RegisterAddress, 2);
    put_number(size, 4);
    const uint8_t status = take_status();
    take_bytes(p_values, size);
    return status;
}

uint8_t WrByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t value)
{
    return WrMulti(p_platform, RegisterAddress, &value, 1);
}

uint8_t RdByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_value)
{
    return RdMulti(p_platform, RegisterAddress, p_value, 1);
}

uint8_t WaitMs(VL53L5CX_Platform *p_platform, uint32_t TimeMs)
{
    (void)p_platform;
    put_number('D', 1);
    put_number(TimeMs, 4);
    return take_status();
}

/* Датчик хранит слова по четыре байта старшим вперёд. */
void SwapBuffer(uint8_t *buffer, uint16_t size)
{
    for (uint32_t at = 0; at + 3 < size; at += 4) {
        for (uint32_t i = 0; i < 2; ++i) {
            const uint8_t byte = buffer[at + i];
            buffer[at + i] = buffer[at + 3 - i];
            buffer[at + 3 - i] = byte;
        }
    }
}
