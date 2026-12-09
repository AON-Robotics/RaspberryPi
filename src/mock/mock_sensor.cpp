#include "vexpi/mock/mock_sensor.hpp"

namespace vexpi {
int MockSensor::readCm() {
    const int reading = next_;
    next_ = next_ == 19 ? 10 : next_+1;
    return reading;
    
}






}