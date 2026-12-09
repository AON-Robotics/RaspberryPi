#pragma once 

namespace vexpi {

    class MockSensor  {
    public:
        int readCm();
    private:
    int next_ = 10;
    }; 
}