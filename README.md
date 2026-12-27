# DepthAI Library

[![Forum](https://img.shields.io/badge/Forum-discuss-orange)](https://discuss.luxonis.com/)
[![Docs](https://img.shields.io/badge/Docs-DepthAI_API-yellow)](https://docs.luxonis.com/software-v3/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](https://opensource.org/licenses/MIT)

DepthAI library for interfacing with Luxonis DepthAI hardware. It's written in C++ and offers Python bindings out of the box.

<p align="center">
  <img src="./images/oak_scan.gif" alt="OAK camera scanning an object" width="600">
</p>

>  **Important — You’re viewing the `v3.x.y` branch.**
>
> * For production projects that still rely on **v2**, check out the
>   [`v2_stable` branch](https://github.com/luxonis/depthai-core/tree/v2_stable).
> * Need to migrate? Follow the step-by-step [v2 → v3 Porting Guide](./V2V3PortinGuide.md).

## Documentation
Documentation is available over at [Luxonis DepthAI API](https://docs.luxonis.com/software-v3/depthai/)

## Examples
For the complete model-description YAML format, see [nn_model_description.yaml](./examples/models/nn_model_description.yaml).

Examples for both C++ and Python are available in the `examples` folder. To see how to build and run them see [README.md](./examples/README.md) for more information.
To build the examples in C++ configure with the following option added:
```
cmake -S. -Bbuild -D'DEPTHAI_BUILD_EXAMPLES=ON'
cmake --build build
```

## Beta features
The `beta` namespace is a staging area for experimental DepthAI features. It
allows new features to be developed and iterated on quickly before they are
promoted to the main `depthai` namespace.

Beta features are well-developed, but minor API and behavioral changes may occur between DepthAI releases without notice.

In C++, beta nodes are available under `dai::beta::node`:

```cpp
auto node = pipeline.create<dai::beta::node::ClassificationParser>();
```

In Python, they are available under `dai.beta.node`:

```python
node = pipeline.create(dai.beta.node.ClassificationParser)
```

On-device execution of Beta nodes is supported only on RVC4. If running Beta nodes on RVC2, DepthAI
automatically configures beta nodes to run on the host.

## Multiple devices in one pipeline

A single `dai::Pipeline` can drive several devices. Devices become part of the pipeline
explicitly with `addDevice(...)` or implicitly when a node is created with an explicit
device; the first device becomes the master (default device) used by nodes created
without one.

```python
pipeline = dai.Pipeline(False)                    # no implicit device
devA = pipeline.addDevice("10.0.0.10")            # promoted to master
devB = pipeline.addDevice("10.0.0.11")

camA = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)          # master
camB = pipeline.create(dai.node.Camera, device=devB).build(dai.CameraBoardSocket.CAM_A)

sync = pipeline.create(dai.node.Sync)             # host Sync aligns both streams
sync.setRunOnHost(True)
camA.requestOutput((640, 400)).link(sync.inputs["a"])
camB.requestOutput((640, 400)).link(sync.inputs["b"])
```

Key behaviors:

- **Device-to-device links.** Linking an output on device A to an input on device B
  inserts a host relay automatically at build time.
- **Partial operation.** Losing one device leaves its streams idle while the rest of
  the pipeline keeps running; the lost device reconnects on its own. Observe this via
  `pipeline.getDeviceState(device)` and `pipeline.setDeviceStateCallback(...)`. The
  pipeline stops itself only when the last device is gone or when a device that
  consumes another device's streams is lost for good. Call
  `pipeline.setStopOnDeviceLoss(True)` to stop when any device that runs a node is
  lost for good (reconnection exhausted); with `device.setMaxReconnectionAttempts(0)`
  it stops as soon as the disconnect is detected.
- **Time.** `getTimestamp()` values are host-clock based and comparable across
  devices; per-device `getTimestampDevice()` values are not (a host `Sync` node
  rejects the DEVICE timestamp source across devices at build).
- **Source devices.** After build, a host node can ask `input.getSourceDevice()` /
  `inputs.getSourceDevices()` which device produces each of its inputs.
- **Per-device configuration.** Every pipeline-level device setter/getter has a
  `(device, ...)` overload; the form without a device targets the master.
- Holistic record/replay is not supported with more than one device yet.

See `examples/{cpp,python}/.../MultiDevice/` for frame sync, a device-to-device relay
and a multi-device host node.

### Running on the device (standalone)

The pipeline process may itself run on an RVC4 and use the local device over shared
memory, with further devices attached over the network:

```python
local = pipeline.addDevice(dai.DeviceInfo.local())   # this RVC4, no search timeout
remote = pipeline.addDevice("10.0.0.11")             # a remote device over TCP
```

Requirements: outbound TCP to each remote device's gate (port 11492) and XLink ports,
and `/tmp` shared with the device runtime for the local socket. Note that
`DEPTHAI_PROTOCOL` and `DEPTHAI_DEVICE_ID_LIST` are process-wide discovery filters -
leave them unset (`any`) when mixing local and remote devices.

## Dependencies
- CMake >= 3.20
- C/C++17 compiler
- Rust, for the image kernels in `rust/imgproc`: the build downloads Rust 1.89.0 (about 110 MB, checked with SHA-256)
  into `<build>/rust`, or into the folder of the environment variable `DEPTHAI_RUST_CACHE_DIR`. For a native build on
  another system than Linux x86-64 and arm64 (glibc), macOS and Windows x64 (MSVC), or without a network, set
  `-D DEPTHAI_RUSTC=<path>` to a `rustc` >= 1.89.
- [Linux] libudev >= 1.0.0
- [optional] OpenCV 4 (required if building examples and for record and replay)
- [optional] PCL (required for point cloud example)

To install libudev on Debian based systems (Ubuntu, etc.): `sudo apt install libudev-dev`

To install OpenCV:
MacOS: `brew install opencv`
Linux: `sudo apt install libopencv-dev`
Windows: `choco install opencv`

To install PCL:
MacOS: `brew install pcl`
Linux: `sudo apt install libpcl-dev`

## Using Python bindings

Installing the latest pre-released version of the library can be done with:
```
python3 -m pip install --extra-index-url https://artifacts.luxonis.com/artifactory/luxonis-python-release-local/ --pre -U depthai
```

or by running:
```
python3 examples/python/install_requirements.py on the branch you want to install
```

For more specific information about Python bindings, see [Python README](./bindings/python/README.md).


## Building

Make sure submodules are updated
```
git submodule update --init --recursive
```

Then configure and build

```
cmake -S . -B build
cmake --build build --parallel [num CPU cores]
```
On Windows it's often required to specify the location of the OpenCV installation. In case you used chocolatey to install OpenCV, you can use the following command:

```
cmake -S . -B build -DOpenCV_DIR=C:/tools/opencv/build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel [num CPU cores]
```
> ℹ️ To speed up build times, use `cmake --build build --parallel [num CPU cores]`.

### Dynamic library

To build a dynamic version of the library configure with the following option added
```
cmake -S . -B build -D'BUILD_SHARED_LIBS=ON'
cmake --build build --parallel [num CPU cores]
```

### Building with a local Basalt source

To iterate on a local checkout of Basalt instead of letting vcpkg fetch it from GitHub, build and install `luxonis/basalt-headers` (`vcpkg_deps` branch) and `luxonis/basalt` (`depthai` branch) into a shared install prefix, then point `depthai-core` to that prefix.

**Prerequisites:** CMake `CONFIG` packages for `Eigen3` (>= 3.4), `Sophus`, `cereal`, `fmt`, `TBB`, `magic_enum`, and `OpenCV` (`core`, `imgproc`, `calib3d`, `highgui`) must be discoverable via your system paths or `CMAKE_PREFIX_PATH` (for example, from a prior `vcpkg_installed/<triplet>` directory).

1. Clone and install `basalt-headers` (use the `vcpkg_deps` branch, which provides CMake install/export rules):
   ```
   git clone -b vcpkg_deps https://github.com/luxonis/basalt-headers.git
   cmake -S basalt-headers -B basalt-headers/build \
       -DCMAKE_INSTALL_PREFIX=/path/to/basalt-install
   cmake --build basalt-headers/build --target install --parallel [num CPU cores]
   ```
2. Clone and install `basalt` (use the `depthai` branch, which provides the `basalt_sdk` target):
   ```
   git clone -b depthai https://github.com/luxonis/basalt.git
   cmake -S basalt -B basalt/build \
       -DBASALT_SDK_ONLY=ON \
       -DCMAKE_PREFIX_PATH=/path/to/basalt-install \
       -DCMAKE_INSTALL_PREFIX=/path/to/basalt-install
   cmake --build basalt/build --target install --parallel [num CPU cores]
   ```
3. Configure and build `depthai-core` with `DEPTHAI_BASALT_SUPPORT=ON` and `CMAKE_PREFIX_PATH` set to the install prefix:
   ```
   cmake -S . -B build \
       -DDEPTHAI_BASALT_SUPPORT=ON \
       -DCMAKE_PREFIX_PATH=/path/to/basalt-install
   cmake --build build --parallel [num CPU cores]
   ```

> ℹ️ By default (`DEPTHAI_VCPKG_INTERNAL_ONLY=ON`), vcpkg does not pull `basalt` and CMake resolves `basalt-headers` and `basalt_sdk` from `CMAKE_PREFIX_PATH`. If you build with `-DDEPTHAI_VCPKG_INTERNAL_ONLY=OFF`, vcpkg enables the `basalt` feature automatically; remove `"basalt"` from `vcpkg.json` (or `cmake/depthaiVcpkgFeatures.cmake`) while iterating locally.

### Building with OKVIS2

Enable `DEPTHAI_OKVIS_SUPPORT` to build `OkvisSLAM`. The node needs DepthAI OpenCV support and an installed OKVIS2 CMake package.

For OKVIS2 revision [`b3481626`](https://github.com/smartroboticslab/okvis2/commit/b3481626), initialize the recursive submodules and build with the same OpenCV, Eigen, and glog packages as DepthAI. Point `CMAKE_PREFIX_PATH` at the matching vcpkg triplet prefix and enable `GFLAGS_USE_TARGET_NAMESPACE` when using a gflags-enabled glog. Use glog 0.7.1 with the DepthAI vcpkg build, including when building the Python module.

The OKVIS2 install must export `DBoW2::DBoW2` and `opengv`. For this upstream revision, make its `okvisConfig.cmake.in` load the installed DBoW2 targets after `find_dependency(DBoW2)`, add `find_dependency(opengv)`, and replace `find_dependency(Glog)` with `find_dependency(glog CONFIG)`. When using the bundled submodules, install their targets and headers alongside OKVIS2.

```bash
cmake -S /path/to/okvis2 -B /path/to/okvis-build \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DBUILD_APPS=OFF -DBUILD_TESTS=OFF -DBUILD_ROS2=OFF -DUSE_NN=OFF \
    -DGFLAGS_USE_TARGET_NAMESPACE=TRUE -DCMAKE_PREFIX_PATH=/path/to/vcpkg_installed/triplet \
    -DCMAKE_INSTALL_PREFIX=/path/to/okvis-install
cmake --build /path/to/okvis-build --target install --parallel 8

cmake -S . -B build -DDEPTHAI_OKVIS_SUPPORT=ON -DDEPTHAI_OPENCV_SUPPORT=ON \
    -DDEPTHAI_BUILD_TESTS=ON -DCMAKE_PREFIX_PATH=/path/to/okvis-install
cmake --build build --target okvis_slam_test --parallel 8
ctest --test-dir build -R '^okvis_slam_test$' --output-on-failure
```

With `DEPTHAI_MERGED_TARGET=OFF`, link applications against `depthai::okvis`.
At runtime, pass the directory containing OKVIS2's `resources/small_voc.yml.gz` to `setVocabularyDir()` or set `OKVIS_VOCABULARY_DIR`.

## Building the FW

The RVC4 firmware is in [device/rvc4](device/rvc4/README.md). Each build of the library builds it automatically from
that folder and embeds it, so the firmware always matches the host library of the same commit.

* The firmware compiles in the public build container
  [`ghcr.io/luxonis/depthai-device-sdk`](https://github.com/luxonis/depthai-core/pkgs/container/depthai-device-sdk).
  The build pulls it: you need an x86-64 host with bash and a running Docker engine.
* The firmware links a prebuilt vendor module. Read its End User License Agreement first
  ([device/rvc4](device/rvc4/README.md#building)), then accept it and the license terms of the Qualcomm AI Runtime SDK:

  ```
  cmake -S . -B build -D DEPTHAI_ACCEPT_VENDOR_EULA=yes -D DEPTHAI_ACCEPT_QUALCOMM_LICENSE=yes
  cmake --build build --parallel [num CPU cores]
  ```

* To skip the firmware build, download a published package with `-D DEPTHAI_DEVICE_RVC4_VERSION=<version>`, use your
  own with `-D DEPTHAI_DEVICE_RVC4_FWP_PATH=<path>/depthai-device-rvc4-fwp.tar.xz`, or build without the RVC4 firmware
  with `-D DEPTHAI_ENABLE_DEVICE_RVC4_FW=OFF`.
* To run another firmware package without a new build, set `DEPTHAI_DEVICE_RVC4_FWP=<path>`
  (see [Environment variables](#environment-variables)).


## Installation and Integration
To install the library as a dynamic library, use the following command (for a static library, set `BUILD_SHARED_LIBS=OFF` and see [Using find_package for integration](#using-find_package-for-integration)):

```
cmake -S . -B build -D'BUILD_SHARED_LIBS=ON' -D'CMAKE_INSTALL_PREFIX=[path/to/install/dir]'
cmake --build build --target install --parallel [num CPU cores]
```

> ℹ️ Make sure to check out our [template C++ project](https://github.com/luxonis/depthai-core-example).

### Verifying installation
To verify the installation works as expected, you can test if the integration project compiles and runs.
This is done by running the following command:

```
cmake -S tests/integration . -B build_integration -D'CMAKE_PREFIX_PATH=[path/to/install/dir]'
cmake --build build_integration --target test --parallel [num CPU cores]
```

### Prebuilt library on Windows
Under releases you may find prebuilt library for Windows, for use in either integration method. See [Releases](https://github.com/luxonis/depthai-core/releases)

### Using find_package for integration

> ℹ️ Due to a non-trivial dependency tree, the integration with `add_subdirectory` is not supported. Use `find_package` instead.

First install the library as described in [Installation and Integration](#installation-and-integration) section.

Then in your CMake project, add the following lines to your `CMakeLists.txt` file:

```cmake

# Add `find_package` and `target_link_libraries` to your project

find_package(depthai CONFIG REQUIRED)
...
target_link_libraries([my-app] PRIVATE depthai::core)
```

And point CMake to your install directory:
```
-D'CMAKE_PREFIX_PATH=[path/to/install/dir]'
```


If library was installed to default search path like `/usr/local` on Linux, specifying `CMAKE_PREFIX_PATH` isn't necessary as CMake will find it automatically.

A static install (`BUILD_SHARED_LIBS=OFF`) also needs the libraries it was built with, so add the vcpkg install directory of that build to the path as well:
```
-D'CMAKE_PREFIX_PATH=[path/to/install/dir];[path/to/build/dir]/vcpkg_installed/[triplet]'
```


### Vcpkg integration
For VCPKG integration, check out the example [here](https://github.com/luxonis/depthai_vcpkg_example).
Note that the VCPKG integration is using a custom branch of DepthAI and we plan to integrate the support for it into the main branch in the future and add it to the official VCPKG repository.


### Using without CMake
You can use the installed library from other build systems (Make, Meson, Bazel, an IDE project, ...). First install the library as described in [Installation and Integration](#installation-and-integration) section.

The install writes `include/depthai/build/definitions.hpp`. This header has the public compile definitions of `depthai::core`, for example OpenCV and protobuf support, and the DepthAI headers include it. You do not need to set `-D` flags. Use the headers and the library of the same install: the header records the definitions of that build.

Compile with C++17 and add:
- `-I[path/to/install/dir]/include`, and the include folder of OpenCV if the library has OpenCV support (for example `/usr/include/opencv4`). If the library has PCL, RTAB-Map or Basalt support, also add the include folders of those libraries.
- `-L[path/to/install/dir]/lib -ldepthai-core`, and the OpenCV libraries that your program uses (for example `-lopencv_core`).

```
g++ -std=c++17 main.cpp -o main \
    -I[path/to/install/dir]/include -I/usr/include/opencv4 \
    -L[path/to/install/dir]/lib -Wl,-rpath,[path/to/install/dir]/lib \
    -ldepthai-core -lopencv_core
```

A static library (`-D BUILD_SHARED_LIBS=OFF`) also needs the archive of the image kernels and the system libraries of
the Rust standard library, after `-ldepthai-core`: `-ldai_imgproc -lgcc_s -lutil -lrt -lpthread -lm -ldl` (Linux),
`-ldai_imgproc -lSystem` (macOS), `dai_imgproc.lib kernel32.lib ntdll.lib userenv.lib ws2_32.lib dbghelp.lib`
(Windows). CMake users get them from the `depthai::core` target.

`definitions.hpp` has only the definitions of the `depthai::core` target. A build with `-D'DEPTHAI_MERGED_TARGET=OFF'` puts the OpenCV and PCL definitions on the separate targets `depthai::opencv` and `depthai::pcl`, so they are not in the header. This section does not cover that build.

The device manager library (`-ldepthai-device-manager`) does not use `definitions.hpp`. Set `-DDEPTHAI_DEVICE_MANAGER_ONLY` when you compile against it.


### Telemetry
We collect some anonymized telemetry to understand how users use the library so we can improve it. This mainly includes which nodes are used most often, how long sessions last, and similar usage information. If you prefer, you can disable telemetry by setting the environment variable `DEPTHAI_TELEMETRY=0`.


### Android
Android is not yet supported on the v3.x.y version of DepthAI. You can still use the v2.x.y version of DepthAI for RVC2 devices or open an issue on this repository to request Android support for v3.x.y.

<!-- Steps:

 - Install Android NDK (for example via Android Studio).
 - Set the NDK path:
```
export ANDROID_HOME=$HOME/.local/lib/Android
export PATH=$PATH:$ANDROID_HOME/emulator:$ANDROID_HOME/platform-tools
export NDK=$ANDROID_HOME/ndk/23.1.7779620/ # Check version
```
 - Ensure a recent version of cmake (apt version is outdated, install snap install cmake --classic)
 - Run cmake, set your ABI and Platform as needed:

```
cmake -S. -Bbuild -DCMAKE_TOOLCHAIN_FILE=$NDK/build/cmake/android.toolchain.cmake -DANDROID_ABI=armeabi-v7a -DANDROID_PLATFORM=android-25
cmake --build build
``` -->



<!-- ### Non-CMake integration (Visual Studio, Xcode, CodeBlocks, ...)

To integrate into a different build system than CMake, the preferred way is to compile as a dynamic library and set the correct build options.
1. First build as dynamic library: [Building Dynamic library](#dynamic-library)
2. Then install: [Installing](#installation-and-integration)

In your non-CMake project (new Visual Studio project, ...)
1. Set needed library directories:
    - `build/install/lib` (for linking to either depthai-core or depthai-opencv)
    - `build/install/bin` (for .dll's)
2. And include directories
    - `build/install/include` (library headers)
    - `build/install/include/depthai-shared/3rdparty` (shared 3rdparty headers)
    - `build/install/lib/cmake/depthai/dependencies/include` (dependency headers)

> ℹ️ Threading library might need to be linked to explicitly.

> ℹ️ Check `build/depthai-core-integration.txt` or `build/depthai-opencv-integration.txt` for up to date define options.
The generated integration file also specifies include paths without requiring installation. -->

## CMake options
Many features of the library can be disabled or enabled using CMake options.
One common option when building the library tests and examples is `DEPTHAI_VCPKG_INTERNAL_ONLY=OFF` which installs a predictable version of OpenCV, PCL and other optional dependencies we also use on the libraries interface.

> ℹ️ When `DEPTHAI_VCPKG_INTERNAL_ONLY=OFF` is used, the library cannot be installed (apart from being installed in the scope of the vcpkg package manager).

For a full list of options, see `cmake/depthaiOptions.cmake` file.

## Environment variables

The following environment variables can be set to alter default behavior of the library without having to recompile

| Environment variable                 | Description                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| ------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| DEPTHAI_LEVEL                        | Sets logging verbosity, 'trace', 'debug', 'info', 'warn', 'error' and 'off'                                                                                                                                                                                                                                                                                                                                                                                                                       |
| XLINK_LEVEL                          | Sets logging verbosity of XLink library, 'debug'. 'info', 'warn', 'error', 'fatal' and 'off'                                                                                                                                                                                                                                                                                                                                                                                                      |
| DEPTHAI_INSTALL_SIGNAL_HANDLER       | Set to 0 to disable installing Backward signal handler for stack trace printing                                                                                                                                                                                                                                                                                                                                                                                                                   |
| DEPTHAI_DEBUGGER                     | Enables debugger-friendly behavior. `ON` is equivalent to `DEPTHAI_WATCHDOG=0` and `DEPTHAI_RPC_READ_TIMEOUT=0`. Explicit values of those variables still take precedence.                                                                                                                                                                                                                                                                                                                        |
| DEPTHAI_WATCHDOG                     | Sets device watchdog timeout. Useful for debugging (`DEPTHAI_WATCHDOG=0`), to prevent device reset while the process is paused.                                                                                                                                                                                                                                                                                                                                                                   |
| DEPTHAI_WATCHDOG_INITIAL_DELAY       | Specifies delay after which the device watchdog starts.                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| DEPTHAI_SEARCH_TIMEOUT               | Specifies timeout in milliseconds for device searching in blocking functions. A device that still answers as held by a host (booted, as for a moment after its previous host exited) is waited for within this time before it is used as found, and one that then stops answering is rebooting and is waited for `DEPTHAI_BOOTUP_TIMEOUT` longer; to try the connection at once instead (it fails while the device is held), pass a `DeviceInfo` with its state set (as `getAllConnectedDevices()` returns them) or set this to 0.                                                                                                                                                                                                                                                                                                                                                                                                                 |
| DEPTHAI_CONNECT_TIMEOUT              | Specifies timeout in milliseconds for establishing a connection to a given device.                                                                                                                                                                                                                                                                                                                                                                                                                |
| DEPTHAI_BOOTUP_TIMEOUT               | Specifies timeout in milliseconds for waiting the device to boot after sending the binary, and for a device seen rebooting after its host died (see `DEPTHAI_SEARCH_TIMEOUT`).                                                                                                                                                                                                                                                                                                                                                                                                        |
| DEPTHAI_RECONNECT_TIMEOUT            | Specifies timeout in milliseconds for reconnecting to a device after a connection loss. If set to 0, reconnect is disabled.                                                                                                                                                                                                                                                                                                                                                                       |
| DEPTHAI_PROTOCOL                     | Restricts default search to the specified protocol. Options: `any`, `usb`, `tcpip`, `tcpshd`.                                                                                                                                                                                                                                                                                                                                                                                                     |
| DEPTHAI_PLATFORM                     | Restricts default search to the specified platform. Options: `any`, `rvc2`, `rvc3`, `rvc4`.                                                                                                                                                                                                                                                                                                                                                                                                       |
| DEPTHAI_RPC_READ_TIMEOUT             | Specifies timeout in milliseconds for reading RPC responses. If 0, wait indefinitely.                                                                                                                                                                                                                                                                                                                                                                                                             |
| DEPTHAI_RPC_WRITE_TIMEOUT            | Specifies timeout in milliseconds for writing RPC requests. If 0, wait indefinitely.                                                                                                                                                                                                                                                                                                                                                                                                              |
| DEPTHAI_DEVICE_MXID_LIST             | Restricts default search to the specified MXIDs. Accepts comma separated list of MXIDs. Lists filter results in an "AND" manner and not "OR"                                                                                                                                                                                                                                                                                                                                                      |
| DEPTHAI_DEVICE_ID_LIST               | Alias to MXID list. Lists filter results in an "AND" manner and not "OR"                                                                                                                                                                                                                                                                                                                                                                                                                          |
| DEPTHAI_DEVICE_NAME_LIST             | Restricts default search to the specified NAMEs. Accepts comma separated list of NAMEs. Lists filter results in an "AND" manner and not "OR". It also looks for NAMEs outside of the host's subnet in case of tcpip.                                                                                                                                                                                                                                                                              |
| DEPTHAI_DEVICE_BINARY                | Overrides device Firmware binary. Mostly for internal debugging purposes.                                                                                                                                                                                                                                                                                                                                                                                                                         |
| DEPTHAI_DEVICE_RVC4_FWP              | Overrides device RVC4 Firmware binary at run time with the firmware package at this path. See also the CMake option `DEPTHAI_DEVICE_RVC4_FWP_PATH`.                                                                                                                                                                                                                                                                                                                                               |
| DEPTHAI_BOOTLOADER_BINARY_USB        | Overrides device USB Bootloader binary. Mostly for internal debugging purposes.                                                                                                                                                                                                                                                                                                                                                                                                                   |
| DEPTHAI_BOOTLOADER_BINARY_ETH        | Overrides device Network Bootloader binary. Mostly for internal debugging purposes.                                                                                                                                                                                                                                                                                                                                                                                                               |
| DEPTHAI_ALLOW_FACTORY_FLASHING       | Internal use only                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| DEPTHAI_LIBUSB_ANDROID_JAVAVM        | JavaVM pointer that is passed to libusb for rootless Android interaction with devices. Interpreted as decimal value of uintptr_t                                                                                                                                                                                                                                                                                                                                                                  |
| DEPTHAI_CACHE_DIR                    | Overrides the default DepthAI cache root directory. Default: macOS `~/Library/Caches/depthai`, Windows `%LOCALAPPDATA%\\depthai\\cache`, Linux `${XDG_CACHE_HOME:-~/.cache}/depthai`                                                                                                                                                                                                                                                                                                              |
| DEPTHAI_CRASHDUMP                    | Directory in which to save the crash dump. Automatic crash dump collection is disabled if set to 0.                                                                                                                                                                                                                                                                                                                                                                                               |
| DEPTHAI_CRASHDUMP_TIMEOUT            | Specifies the duration in milliseconds to wait for device reboot when obtaining a crash dump. Automatic crash dump collection is disabled if set to 0.                                                                                                                                                                                                                                                                                                                                            |
| DEPTHAI_TELEMETRY                    | Telemetry is enabled by default. Set to `0` or `false` to disable event capture.                                                                                                                                                                                                                                                                                                                                                                                                                  |
| DEPTHAI_TELEMETRY_URL                | Overrides the telemetry capture URL.                                                                                                                                                                                                                                                                                                                                                                                                                                                              |
| DEPTHAI_TELEMETRY_API_KEY            | Overrides the telemetry API key.                                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| DEPTHAI_DISABLE_CRASHDUMP_COLLECTION | Disables automatic crash dump collection used to improve the library                                                                                                                                                                                                                                                                                                                                                                                                                              |
| DEPTHAI_DISABLE_STARTUP_NOTIFICATIONS| Startup notifications are enabled by default when CURL support is available. Set to `1` or `true` to disable fetching and displaying them. |
| DEPTHAI_STARTUP_NOTIFICATIONS_URL    | Overrides the startup notification JSON URL. Defaults to `https://depthai-releases.luxonis.com/startup_notifications.json`. Requires CURL support. |
| DEPTHAI_HUB_EVENTS_BASE_URL          | URL for events of the Luxonis Hub                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| DEPTHAI_HUB_API_KEY                  | API key for the Luxonis Hub                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| DEPTHAI_ZOO_INTERNET_CHECK           | (Default) 1 - perform internet check, if available, download the newest model version 0 - skip internet check and use cached model                                                                                                                                                                                                                                                                                                                                                                |
| DEPTHAI_ZOO_INTERNET_CHECK_TIMEOUT   | (Default) 1000 - timeout in milliseconds for the internet check                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| DEPTHAI_ZOO_CACHE_PATH               | (Default) `${DEPTHAI_CACHE_DIR}/models` - Folder where cached zoo models are stored                                                                                                                                                                                                                                                                                                                                                                                                               |
| DEPTHAI_ZOO_MODELS_PATH              | (Default) depthai_models - Folder where zoo model description files are stored                                                                                                                                                                                                                                                                                                                                                                                                                    |
| DEPTHAI_RECORD                       | Enables holistic record to the specified directory.                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| DEPTHAI_REPLAY                       | Replays holistic replay from the specified file or directory.                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| DEPTHAI_REPLAY_ON_END                | How that replay ends when it is enabled with `DEPTHAI_REPLAY`: `loop` (default), `stop` (play once and stop the pipeline after every stream finishes), or `nothing` (play once and leave the pipeline running). Overrides `replayOnEnd` in the recording's `record_config.json`. It does not apply when replay is started with `pipeline.enableHolisticReplay`. |
| DEPTHAI_PROFILING                    | Enables runtime profiling of data transfer between the host and connected devices. Set to 1 to enable. Requires DEPTHAI_LEVEL=debug or lower to print.                                                                                                                                                                                                                                                                                                                                            |
| DEPTHAI_PIPELINE_DEBUGGING           | Enables pipeline debugging with state dumps. DEPTHAI_LEVEL=trace is required to print the state dumps.                                                                                                                                                                                                                                                                                                                                                                                            |
| DEPTHAI_AUTOCALIBRATION              | Runs recalibration of the stereo pair and, by default, flashes successful calibration to non-volatile memory (EEPROM). `CONTINUOUS`: runs check repetitively; `ON_START`: runs calibration only at the start of the pipeline; `OFF`: no recalibration. The same mode can be configured from code with `pipeline.setAutoCalibrationMode(...)`. If this environment variable is set, it overrides the pipeline-set value. AutoCalibration currently initializes only for stereo inputs at 1280x800. |


## Running tests

For pull requests targeting `main` or `develop`, expand the successful checks
in the PR merge panel and open **Details** beside **Run C++ tests** or
**Run Python tests**. The check summary links to its
workflow run; select **Re-run all jobs** there to run the full suite.
You can also open the latest workflow run directly from GitHub Actions.
No `testable` label is needed for a manual rerun of these suites.
HIL tests do not run when a PR is opened. Adding the `testable` label runs them,
and each later push runs them again while the label is on the PR. A new push
cancels a HIL run that is still in progress. Without the label, open
**Details** beside **Run HIL tests** after a push and select **Re-run all jobs**
to run them on the new commit. To rerun failed HIL tests, select
**Re-run all jobs** in that run.
Adding the `testable` label also starts the full C++ and Python suites. PR
updates and approvals do not start them, even while the label remains on the PR.
After pushing new commits, select the new run; rerunning an older run tests
its original commit. Lightweight style and binding checks still run on PR updates.

To run the tests build the library with the following options
```
cmake -S. -Bbuild -D'DEPTHAI_TEST_EXAMPLES=ON' -D'DEPTHAI_BUILD_TESTS=ON' -D'DEPTHAI_BUILD_EXAMPLES=ON'
cmake --build build
```

Then navigate to `build` folder and run `ctest` with specified labels that denote device type to test on.
Currently available labels:
 - usb
 - poe
 - rvc2
 - rvc4

```
cd build
# Run tests on RVC2 devices
ctest -L rvc2
# Run tests on RVC4 devices
ctest -L rvc4
```

## Style check

The library uses clang format to enforce a certain coding style.
If a style check is failing, run the `clangformat` target, check the output and push changes.

To use this target clang format must be installed, preferably clang-format-18
```
sudo apt install clang-format-18
```
or using pip
```
python -m pip install clang-format==18.1.0
```

And to apply formatting
```
cmake --build build --target clangformat
```

## Documentation generation

Doxygen is used to generate documentation. Follow [doxygen download](https://www.doxygen.nl/download.html#srcbin) and install the required binaries for your platform.

After that specify CMake define `-D'DEPTHAI_BUILD_DOCS=ON'` and build the target `doxygen`

## Debugging tips

Debugging can be done using **Visual Studio Code** and either **GDB** or **LLDB** (extension 'CodeLLDB').
LLDB in some cases was much faster to step with and resolved more `incomplete_type` variables than GDB. Your mileage may vary though.


## Troubleshooting

### Build fails with missing OpenCV dependency

If your build process happen to fail due to OpenCV library not being found, but you have the OpenCV installed, please
run build with additional `-D'OpenCV_DIR=...` flag (replacing default Ubuntu path `/usr/lib/x86_64-linux-gnu/cmake/opencv4` with yours)

```
cmake -S. -Bbuild -D'OpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4'
```

Now the build process should correctly discover your OpenCV installation

### Build fails due to out of memory killer
If your build process is killed by the out of memory killer, you can try to reduce the number of parallel jobs used during the build process.

The error usually looks something like this:
```
c++: fatal error: Killed signal terminated program cc1plus
```

You can do this by passing the `--parallel` flag with a lower number of jobs to the `cmake --build` command, for example:
```
cmake --build build --parallel 2
```
