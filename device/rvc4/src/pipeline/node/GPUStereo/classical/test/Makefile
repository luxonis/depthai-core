# Standalone build of the classical stereo engine test harness (NOT part of the firmware CMake).
#
# Device (aarch64) build inside the RVC4 firmware build image (Luxonis OS SDK sets CXX + sysroot):
#   docker run --rm -v <worktree>:/work -w /work/src/pipeline/node/GPUStereo/classical/test \
#     --user $(id -u):$(id -g) gitlab.luxonis.com:5050/luxonis/rvc4-private/luxonis-os-rvc4:1.30.1 \
#     bash -c 'source /prepare-env.sh && make aarch64'
# Host debug build (any OpenCL ICD; NEON emulated with SIMDe, SIMDE_INC=<dir containing simde/>):
#   make host SIMDE_INC=/path/to/simde-include
SRC = classical_test.cpp ../ClassicalStereo.cpp ../classical_native.cpp ../classical_kernels.cpp
HDR = ../ClassicalStereo.hpp ../classical_native.h ../classical_kernels.h ../neon_compat.h
COMMON = -O3 -std=c++17 -pthread -ffp-contract=off -Wall -Wextra -Wno-unused-parameter -DCL_TARGET_OPENCL_VERSION=200

aarch64: classical_test_aarch64
classical_test_aarch64: $(SRC) $(HDR)
	$(CXX) $(COMMON) -march=armv8.2-a+dotprod+fp16 -o $@ $(SRC) -lOpenCL

bench_native_aarch64: bench_native.cpp ../classical_native.cpp ../classical_native.h ../neon_compat.h
	$(CXX) $(COMMON) -march=armv8.2-a+dotprod+fp16 -o $@ bench_native.cpp ../classical_native.cpp -ldl

host: classical_test_host
classical_test_host: $(SRC) $(HDR)
	g++ $(COMMON) -march=native -I$(SIMDE_INC) -o $@ $(SRC) -lOpenCL

clean:
	rm -f classical_test_aarch64 classical_test_host bench_native_aarch64
.PHONY: aarch64 host clean
