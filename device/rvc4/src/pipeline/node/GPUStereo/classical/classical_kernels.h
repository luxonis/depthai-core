#pragma once

#include <cstddef>

namespace classical {

// OpenCL sources of the classical stereo method as Python %-format templates (generated from the
// reference method.py by tools/gen_kernels.py; substituted by ClassicalStereo).
// kKernelTemplate: the main program (method.py KERNELS).
extern const char* const kKernelTemplate;
extern const char* const kKernelPrefix_wi;  // the part of kKernelTemplate that the "wi" program needs

// The reference's extra (Phase S) programs: the first prefixLen characters of kKernelTemplate
// followed by own (method.py KERNELS_IMG / _RF / _WI / _Q / _BW).
struct KernelProgram {
    const char* name;  // "img", "rf", "wi", "q", "bw"
    size_t prefixLen;
    const char* own;
};
extern const KernelProgram kKernelPrograms[];
extern const int kKernelProgramCount;

}  // namespace classical
