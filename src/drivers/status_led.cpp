#include "drivers/status_led.h"

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>

#include "board/yd_rp2040_hub.h"

namespace drivers {

namespace {

Adafruit_NeoPixel g_pixel(1, board::kRgbLedPin, NEO_GRB + NEO_KHZ800);
constexpr uint8_t kLevel = 40;   // из 255: светодиод яркий, в глаза светить незачем

// Горит ли светодиод в момент phase_ms внутри периода.
bool blink(uint32_t now_ms, uint32_t period_ms, uint32_t on_ms) {
    return (now_ms % period_ms) < on_ms;
}

}  // namespace

void StatusLed::begin() {
    pinMode(board::kBlueLedPin, OUTPUT);
    digitalWrite(board::kBlueLedPin, LOW);
    g_pixel.begin();
    g_pixel.clear();
    g_pixel.show();
}

void StatusLed::set_manual_color(uint8_t red, uint8_t green, uint8_t blue) {
    manual_[0] = red;
    manual_[1] = green;
    manual_[2] = blue;
}

void StatusLed::show(bool on, uint8_t red, uint8_t green, uint8_t blue) {
    if (!on) {
        red = 0;
        green = 0;
        blue = 0;
    }
    const uint32_t wanted = (static_cast<uint32_t>(on) << 24) | (static_cast<uint32_t>(red) << 16) |
                            (static_cast<uint32_t>(green) << 8) | blue;
    if (wanted == shown_) {
        return;
    }
    shown_ = wanted;
    digitalWrite(board::kBlueLedPin, on ? HIGH : LOW);
    g_pixel.setPixelColor(0, g_pixel.Color(red, green, blue));
    g_pixel.show();
}

void StatusLed::update(uint32_t now_ms) {
    switch (mode_) {
        case LedMode::kBoot:
            show(true, kLevel, kLevel, kLevel);
            break;
        case LedMode::kIdle:
            show(blink(now_ms, 2000, 60), 0, 0, kLevel);
            break;
        case LedMode::kLinked:
            show(blink(now_ms, 1000, 500), 0, kLevel, 0);
            break;
        case LedMode::kSimulation: {
            const uint32_t phase = now_ms % 1000;
            show(phase < 80 || (phase >= 200 && phase < 280), kLevel, 0, kLevel);
            break;
        }
        case LedMode::kError:
            show(blink(now_ms, 200, 100), kLevel, 0, 0);
            break;
        case LedMode::kManual:
            show(true, manual_[0], manual_[1], manual_[2]);
            break;
    }
}

}  // namespace drivers
