# dai_imgproc: the image kernels of depthai-core

The internal pixel work of depthai-core (host library and RVC4 firmware) runs on these Rust kernels instead of OpenCV.
Each kernel gives exactly the bytes of OpenCV 4.11.0 as the nightly wheel builds it (x86-64, no intrinsics), at every
SIMD level and on arm64. Kernels without an OpenCV origin, such as `src/tensor`, give exactly the bytes of the depthai-core C++
code that they replaced. Some kernels also have an OpenCL form (`src/gpu`, RVC4 firmware only) with the same bytes.

```text
nodes, ImgFrame.cpp, ...          call dai::imgproc (src/imgproc/*.hpp): views in, std::runtime_error on an error
src/imgproc/*.cpp                 the only callers of the C interface include/dai_imgproc.h
rust/imgproc/src/<module>/        the kernels; src/*.rs the shared parts
tests/src/onhost_tests/imgproc/   golden tests: <module>_test.cpp and the recorded hashes data/<module>.tsv
```

## Rules

- **Exact pixels.** Port from the OpenCV 4.11.0 source, not from memory. Keep the order of the float operations of the
  scalar OpenCV code: no `mul_add`, no FMA, no `rsqrt`/`rcp` estimates, no other order of a sum. Integer and fixed-point
  code may use any SIMD. The first line of a ported file names its OpenCV files.
- **No dependency.** Rust `std` only, no crates. CMake calls `rustc` directly (no cargo).
- **One pool.** Large work goes through `par::rows`/`par::rows_mut` with an estimate of its single-thread time
  (`NS_PER_PX` of the kernel times the pixels). A kernel never starts or waits for a thread itself.
- **Argument checks.** Each export is written with `export!` (a panic becomes a status). C views go through
  `abi::src`/`abi::dst`, C arrays through `abi::values`/`array`/`optional`; an output calls `abi::no_overlap`. A buffer
  whose size comes from a parameter and not from a frame goes through `abi::zeros`: Rust stops the process when `vec!`
  gets no memory. A kernel accepts only the types, channels and modes that a C++ caller uses; the others give
  `Error::Type` or `Error::Arg`.
- **SIMD.** A body runs through `simd::dispatch(#[inline(always)] || ..)`: one instance for SSE2 and one for AVX2 on
  x86-64, NEON on arm64. A helper that the body calls in a loop needs `#[inline(always)]`, else it stays an SSE2 call.
  `dispatch_avx512` (a third instance) and hand-written lanes only where they measured 10 % faster.

## GPU (feature `gpu`, Adreno 740 of the RVC4 camera, measured with compiler E031.42.20.00)

- 8-lane `ushort`/`uchar` vector code makes the compiler abort, and after that every program build of the process fails,
  also those of the nodes. Build each new kernel on a camera before a node uses it; PoCL does not show this.
- `fma()` is emulated (13 times a multiply and an add). Where the CPU code fuses `a * b + c`, compute the rounding
  with integers (`fma_cq` in `cl/depth.cl`).
- One submission costs at least 0.3 ms wall and 0.2 ms CPU, three times more at 30 submissions per second (low clocks):
  chain the kernels of a node into one submission.
- The driver shares the GPU equally between contexts, not between queues or threads. Each thread has its own context
  (`runtime::SLOT`): with one context for all, 13 nodes next to a neural network on the GPU made only a third of the
  pictures.
- Shared dma-buf memory is IO-coherent (`cl_qcom_ext_host_ptr_iocoherent`): no map and unmap for each frame, they double
  the time of a small submission.
- Load 8 pixels per work-item (`vload8`/`vstore8`): 0.115 ms against 0.40 ms per 1280x800 pass.

## Build

The depthai-core build compiles the crate (`cmake/depthaiRust.cmake`): pinned Rust 1.89.0, one code unit, fat LTO,
about 40 s. Only the symbols `dai_*` stay global, and they are hidden.

In the RVC4 firmware the crate is a library of its own, `libdai_imgproc.so`, next to the program. The objects of stable
Rust have no BTI mark, and one object without it switches the branch protection off for the whole program.

For work on the crate alone:

```bash
cargo build --release                  # the same flags as CMake; measure only with this build
cargo test --profile quick             # 16 code units, thin LTO: a few seconds after a change, not for timings
cargo fmt --check && cargo clippy --profile quick --all-targets -- -D warnings      # also --target aarch64-unknown-linux-gnu
```

## Test

```bash
cmake -S . -B build -D DEPTHAI_BUILD_TESTS=ON && cmake --build build --target imgproc_<module>_test
ctest --test-dir build -R imgproc_
```

A golden test (`golden.hpp`) runs each case at each SIMD level of the CPU and compares a hash of the output bytes with
`data/<module>.tsv`. It also fails when a byte outside the output changed. The recorded hashes are the outputs of
OpenCV 4.11.0 for the same inputs: a change of a kernel must keep them. Choose the cases so that each edge that a caller
can reach is covered once: sizes 1, 2 and odd, padding, each type, channel count, border and mode in use, each SIMD
tail, more than one thread. Rust unit tests (`#[cfg(test)] mod tests` at the end of a file) are only for what a golden
test cannot reach: the pool, argument checks, tables.

## A new kernel

1. Read the OpenCV source of the function. Note each rounding, saturation and operation order.
2. Write the export in `src/<module>/<file>.rs`: `export! { fn dai_<module>_<kernel>(src_img: *const DaiImage, ..) { .. } }`.
   Arguments are `*const DaiImage`, pointers to numbers, `i32`, `u32`, `f32`, `f64`.
3. Add its prototype to `include/dai_imgproc.h`.
4. Add the C++ function to `src/imgproc/<Module>.hpp/.cpp`: `check(dai_<module>_<kernel>(src.abi(), dst.abi()), "<name>");`.
5. Call it from the node; a node gets views from `planeView(frame, i)` and its output from `prepareOutput(frame, ..)`.
6. Add the golden cases and their hashes, recorded from OpenCV 4.11.0 on x86-64.

## Licences

The ported files are derived from OpenCV (Apache-2.0, some files BSD-3-Clause). The executables also contain the Rust
standard library. Both notices are in `notices/opencv-derived-LICENSE` and `notices/rust-std-LICENSE`; the RVC4 firmware
package has them in `legal/`.
