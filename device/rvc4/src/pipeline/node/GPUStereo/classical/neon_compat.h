/* NEON intrinsics on the device (aarch64), emulated with SIMDe elsewhere (x86 debug builds),
   as the reference's neon_compat.h. */
#ifndef CLASSICAL_NEON_COMPAT_H
#define CLASSICAL_NEON_COMPAT_H
#if defined(__aarch64__)
#include <arm_neon.h>
#else
#define SIMDE_ENABLE_NATIVE_ALIASES
#include <simde/arm/neon.h>
#endif
#endif
