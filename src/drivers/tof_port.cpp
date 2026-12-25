#include "drivers/tof_port.h"

#include "board/yd_rp2040_hub.h"

namespace drivers {

void TofPort::send_address(uint16_t address) {
    TwoWire& bus = mux_.bus();
    bus.beginTransmission(board::kTofAddress);
    bus.write(static_cast<uint8_t>(address >> 8));
    bus.write(static_cast<uint8_t>(address & 0xFF));
}

// Зависший датчик держит линию данных, пока открыт его канал, и закрывает собой шину: сброс отключает его сразу.
BusResult TofPort::refused() {
    mux_.hard_reset();
    return BusResult::kNack;
}

BusResult TofPort::write(uint8_t channel, uint16_t address, const uint8_t* data, uint8_t size) {
    if (!mux_.select(channel)) {
        return BusResult::kMuxFailed;
    }
    send_address(address);
    mux_.bus().write(data, size);
    return mux_.bus().endTransmission() == 0 ? BusResult::kOk : refused();
}

BusResult TofPort::read(uint8_t channel, uint16_t address, uint8_t* data, uint8_t size) {
    if (!mux_.select(channel)) {
        return BusResult::kMuxFailed;
    }
    TwoWire& bus = mux_.bus();
    send_address(address);
    if (bus.endTransmission(false) != 0 || bus.requestFrom(board::kTofAddress, size) != size) {
        return refused();
    }
    for (uint8_t i = 0; i < size; ++i) {
        data[i] = static_cast<uint8_t>(bus.read());
    }
    return BusResult::kOk;
}

}  // namespace drivers
