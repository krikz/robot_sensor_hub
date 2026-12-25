/*
 * Драйвер ST проделывает с датчиком то же, что прошивка платы: находит, загружает, настраивает на сетку
 * 8x8, измеряет, останавливает и переводит на 4x4. Что при этом уходит в датчик, записывает record.mjs.
 */
#include <stdio.h>
#include <stdlib.h>

#include "vl53l5cx_api.h"

void report(const char *text);    /* platform.c */

static VL53L5CX_Configuration sensor;
static VL53L5CX_ResultsData results;

static void called(const char *call, uint8_t status)
{
    char text[160];

    snprintf(text, sizeof(text), "{\"call\": \"%s\", \"status\": %u}", call, status);
    report(text);
    if (status != VL53L5CX_STATUS_OK) {
        exit(1);
    }
}

#define RUN(call) called(#call, call)

/* До первого кадра новой сетки в памяти датчика лежит прошлый: ждём дольше периода. */
static void take_frame(uint8_t zones, uint32_t period_ms)
{
    char text[4096];
    uint8_t ready = 0;
    int used;

    WaitMs(&sensor.platform, period_ms + 20);
    RUN(vl53l5cx_check_data_ready(&sensor, &ready));
    if (!ready) {
        called("no frame", 1);
    }
    RUN(vl53l5cx_get_ranging_data(&sensor, &results));

    used = snprintf(text, sizeof(text), "{\"size\": %u, \"zones\": [", (unsigned)sensor.data_read_size);
    for (uint8_t zone = 0; zone < zones; ++zone) {
        used += snprintf(&text[used], sizeof(text) - (size_t)used, "%s[%u, %d]", zone ? ", " : "",
                         results.target_status[zone], results.distance_mm[zone]);
    }
    snprintf(&text[used], sizeof(text) - (size_t)used, "]}");
    report(text);
}

int main(void)
{
    uint8_t alive = 0;

    sensor.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
    RUN(vl53l5cx_is_alive(&sensor, &alive));
    if (!alive) {
        called("not alive", 1);
    }
    RUN(vl53l5cx_init(&sensor));

    RUN(vl53l5cx_set_resolution(&sensor, VL53L5CX_RESOLUTION_8X8));
    RUN(vl53l5cx_set_ranging_frequency_hz(&sensor, 5));
    RUN(vl53l5cx_set_ranging_mode(&sensor, VL53L5CX_RANGING_MODE_CONTINUOUS));
    RUN(vl53l5cx_set_target_order(&sensor, VL53L5CX_TARGET_ORDER_CLOSEST));
    RUN(vl53l5cx_start_ranging(&sensor));
    take_frame(64, 200);
    RUN(vl53l5cx_stop_ranging(&sensor));

    RUN(vl53l5cx_set_resolution(&sensor, VL53L5CX_RESOLUTION_4X4));
    RUN(vl53l5cx_set_ranging_frequency_hz(&sensor, 10));
    RUN(vl53l5cx_set_ranging_mode(&sensor, VL53L5CX_RANGING_MODE_CONTINUOUS));
    RUN(vl53l5cx_set_target_order(&sensor, VL53L5CX_TARGET_ORDER_CLOSEST));
    RUN(vl53l5cx_start_ranging(&sensor));
    take_frame(16, 100);
    RUN(vl53l5cx_stop_ranging(&sensor));
    return 0;
}
