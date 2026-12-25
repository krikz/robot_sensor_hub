/*
 * Настройки и функции платформы, которые драйвер ST ждёт от того, кто его собирает.
 *
 * Прошивке отсюда нужно одно число - VL53L5CX_NB_TARGET_PER_ZONE: от него зависит одна ячейка
 * таблицы настроек. Функции обмена пишет стенд сверки (tools/st_reference), там драйвер собран целиком.
 */
#ifndef PLATFORM_H_
#define PLATFORM_H_

#include <stdint.h>
#include <string.h>

/* На зону одна цель - ближайшая. */
#define VL53L5CX_NB_TARGET_PER_ZONE 1U

/* Кадр только с тем, что нужно хабу: число целей, расстояние, состояние. Так он в три раза короче. */
#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

typedef struct
{
    uint16_t address;
} VL53L5CX_Platform;

uint8_t RdByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_value);
uint8_t WrByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t value);
uint8_t RdMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size);
uint8_t WrMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size);
void SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t WaitMs(VL53L5CX_Platform *p_platform, uint32_t TimeMs);

#endif /* PLATFORM_H_ */
