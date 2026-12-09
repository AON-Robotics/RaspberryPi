#include "vexpi/mock/mock_sensor.hpp"
#include "vexpi/protocol/vex_packet.hpp"


int main() {
    vexpi::MockSensor sensor;
    for (int cm = 10; cm <=19; ++cm) {
        if (sensor.readCm() != cm) return 1;
        if (vexpi::packet::mockDistance (cm) != "M," + std::to_string(cm) + "\n") return 2;
    }
    if (sensor.readCm() != 10) return 3;
    if (!vexpi::packet::mockDistance (9).empty()) return 4;
    if (!vexpi::packet::mockDistance(20).empty()) return 5;
    return 0;
    }



