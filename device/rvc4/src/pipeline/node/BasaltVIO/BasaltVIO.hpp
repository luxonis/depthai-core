#pragma once

#include "IMU.hpp"
#include "depthai/basalt/BasaltVIO.hpp"

namespace dai {
namespace gate {

class BasaltVIO : public dai::node::BasaltVIO {  // the host node's code, run as a firmware thread
   public:
    constexpr static const char* NAME = node::BasaltVIO::NAME;
    BasaltVIO() : BasaltVIO(std::make_unique<Properties>()) {}
    explicit BasaltVIO(std::unique_ptr<Properties> props) : dai::node::BasaltVIO(std::move(props)) {}
    bool runOnHost() const override {
        return true;  // Runs as a firmware thread (ARM CPU)
    }
    void buildStage1() override {}  // the host validated the mode

   protected:
    std::string readImuModel() override {
        return IMU::getIMUVersion();  // what the host gets from getConnectedIMU()
    }
};

}  // namespace gate
}  // namespace dai
