#include "depthai/utility/SharedMemory.hpp"

namespace dai {

SharedMemory::~SharedMemory() {
    closeFd();
}

}  // namespace dai
