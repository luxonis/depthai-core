#pragma once

#include <cstdint>
#include <functional>

namespace dai {
namespace imgproc {

enum class SimdLevel : int { Base = 0, Avx2 = 1, Avx512 = 2 };

SimdLevel setSimdCap(SimdLevel cap);
void parallelFor(int count, double workNs, const std::function<void(int)>& task);
void parallelFor(int count, double workNs, int maxThreads, const std::function<void(int)>& task);
void check(std::int32_t status, const char* function);

}  // namespace imgproc
}  // namespace dai
