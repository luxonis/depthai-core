# dai2dai proof of concept

One depthai pipeline across several depthai processes: a master (a laptop, a server, or the first
device of a group) and devices that each run their share of the nodes. It is a Python layer on top
of depthai. On a device it runs on the device build of depthai (`depthai-python` from `device/rvc4`),
so a device's nodes run in the same process as `dai-serve` and the app's own nodes. The master needs
the same depthai version: a host build of the same commit, or a device as the master.

The plan it tests is "depthai-core as one library (dai-to-dai)". It shows:

- **Launched devices:** `Pipeline(False)` plus `addDevice(id)`. The device's gate starts `dai-serve`
  as an app session (depthai-gate branch `dai2dai`); the master syncs the app folder (only changed
  files) and sends the device its part of the graph.
- **Layers on the gate, each uploaded once:** the device build of depthai (`depthai-python`, the
  libraries it loads and `run.sh`, per content hash), the `dai2dai` package, and the app's Python
  dependencies (`requirements.txt` resolved on the master into aarch64 wheels, per requirements hash).
- **C++ nodes:** the app's `cpp/` folder is built incrementally for aarch64 (cross toolchain) and for
  the master; the libraries land in `lib/<arch>/` of the app folder, so the sync ships only the
  ones that changed, and a node loads its library with ctypes.
- **Self-started devices:** `addDevice(id, wait=True)` waits for a `dai-serve` the user started.
- **Groups:** `Pipeline(devices=[...])`. Every listed device runs the same script and builds the
  same graph; the first listed device is the master. `start()` refuses a member with a different
  app build or a different pipeline.
- **Collective `start()`:** waits for every device, checks depthai version, app digest and pipeline
  hash, then starts every device's nodes.
- **Custom Python nodes on devices**, fed directly by other devices: links between devices connect
  device to device, never through the master.
- **Frames without a copy:** an app that runs on the device gets the frame buffers of the device's
  nodes, not copies. The buffers are few (10 for a camera output, 6 for most other nodes), and the
  frames in the app's queues count too: when the app holds them all, the node waits until it releases
  one. An app that is slower than the camera should have a short queue, or it slows the camera down:
  `createOutputQueue(maxSize=1, blocking=False)`. The device's nodes may still read the same pixels,
  so write into a copy: `frame.clone()`.
- **Failures:** a crash or a lost link anywhere stops the whole pipeline.

It leaves out:

- **Containers and oak-agent.** The gate runs `dai-serve` as a plain process with the layers on
  `PYTHONPATH`; the real design runs it in a container through oak-agent.
- **C++ nodes as depthai nodes.** A C++ node here is a C library called from a Python node, not a
  `dai::Node` subclass; a real implementation would load C++ node types into `dai-serve`.
- **Reattach, and message types other than ProtoSerializable ones and `Buffer`.**

## API

```python
import depthai as dai
import dai2dai
from nodes import FrameStats            # custom nodes live in a module of the app folder

with dai2dai.Pipeline(False) as p:
    a = p.addDevice("<ip A>")                     # launched
    b = p.addDevice("<ip B>", wait=True)          # self-started
    cam = p.create(dai.node.Camera, a).build(dai.CameraBoardSocket.CAM_A)
    frames = cam.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=15)
    stats = p.create(FrameStats, b).build(frames)  # runs on b, fed straight from a
    q = stats.out.createOutputQueue()             # live on the master after start()
    p.start()
    while p.isRunning():
        print(q.get())
```

Nodes without a device run on the master. Attributes set on a node before `start()`
(`node.fps = 30`) are replayed where the node runs.

## Run

On one machine, with synthetic sources and local `dai-serve` processes:

```bash
cd poc/dai2dai && PY=python3 bash tests/run_local.sh
```

Through the dai2dai gate, from any machine that reaches the devices (a Luxonis compute box with
office access works). Deploy the gate on the devices first, from their HIL session container
(adb is only used for that): `tests/hil_gate.sh deploy <depthai-gate>/python <adb serials>`, and
`tests/hil_gate.sh restore` afterwards. Then:

```bash
cd poc/dai2dai && PY=python3 bash tests/run_gate.sh <ip A> <ip B>      # 17 checks: start, warm start, Python edit, C++ edit, new dependency, crash
PYTHONPATH=. python3 tests/gate_group.py examples/group <ip A>,<ip B> 10  # group deployment through the gates
```

The C++ build needs `aarch64-linux-gnu-g++`, CMake and Ninja on the master. A master that is not a
device finds the device build of depthai in `DAI2DAI_DEVICE_RUNTIME`: the folder that
`device/rvc4` packs with `depthai-python`, its libraries and `run.sh`.

Without the gate change (these scripts start dai-serve on the released 3.13.0 wheel, without the device build),
on a HIL session container with OAK4 devices on USB (adb) and the network: copy this folder to
`~/work/poc/dai2dai`, put the depthai 3.13.0 aarch64 wheel's `depthai.cpython-310-aarch64-linux-gnu.so`,
`depthai/` and `depthai.libs/` in `~/work/rt/site`, adb in `~/work/platform-tools`, then:

```bash
. tests/hil_env.sh
cd examples/launched && $PY main.py <ip A> <ip B>
bash tests/hil_crash.sh <ip A> <ip B> <adb serial B> <adb serial A>
bash tests/hil_wait_group.sh <ip A> <ip B> <adb serial A> <adb serial B>
```

## Layout

- `dai2dai/api.py`: `Pipeline`, `DeviceRef`, the recording proxies, `serve()`, `runningOnDevice()`.
- `dai2dai/graph.py`: the recorded graph (an ordered list of operations) and its hash.
- `dai2dai/master.py`: the collective `start()` on the master and the watchdog that stops everything.
- `dai2dai/participant.py`: a device's side of a session (`serve` and `group` roles).
- `dai2dai/runtime.py`: builds one participant's share as a real depthai pipeline, plus the bridges.
- `dai2dai/data.py`, `dai2dai/wire.py`: one TCP connection per stream, depthai messages on it.
- `dai2dai/sync.py`: the app folder, its digest and the delta sync.
- `dai2dai/launch.py`: launchers: `gate` (default; layers and app sessions), `adb`, `local`.
- `dai2dai/native.py`, `dai2dai/toolchains/`: the C++ build of the app's `cpp/` folder.
- `dai2dai/deps.py`: `requirements.txt` into a layer of aarch64 wheels.
