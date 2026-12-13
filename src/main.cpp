// Прошивка платы датчиков робота (robot_sensor_hub) для модуля YD-RP2040.
//
// Плата читает датчики, сама держит обороты кулеров и шлёт хосту поток коротких двоичных
// кадров по USB и UART; хост присылает только команды. Протокол - docs/protocol.md.
#include <Arduino.h>

#include "app/hub.h"

static app::Hub g_hub;

void setup() {
    g_hub.begin();
}

void loop() {
    g_hub.loop();
}
