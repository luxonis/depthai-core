# dai2dai proof of concept

One depthai pipeline across several depthai processes: a master (a laptop, a server, or the first
device of a group) and devices that each run their share of the nodes. It is a Python layer on top
of a released depthai (3.13.0), so the host and the devices run the same version without a build.

The plan it tests is "depthai-core as one library (dai-to-dai)". It shows:

- **Launched devices:** `Pipeline(False)` plus `addDevice(id)`. The master starts `dai-serve` on the
  device, syncs the app folder (only changed files), and sends the device its part of the graph.
- **Self-started devices:** `addDevice(id, wait=True)` waits for a `dai-serve` the user started.
- **Groups:** `Pipeline(devices=[...])`. Every listed device runs the same script and builds the
  same graph; the first listed device is the master. `start()` refuses a member with a different
  app build or a different pipeline.
- **Collective `start()`:** waits for every device, checks depthai version, app digest and pipeline
  hash, then starts every device's nodes.
- **Custom Python nodes on devices**, fed directly by other devices: links between devices connect
  device to device, never through the master.
- **Failures:** a crash or a lost link anywhere stops the whole pipeline.

It leaves out:

- **The merged library.** A device-side process is depthai Python talking to its local firmware
  through the gate, as standalone apps do today; it does not own the camera in-process.
- **Gate and oak-agent changes.** On HIL testbeds, adb starts `dai-serve` natively on the OAK4
  (`DAI2DAI_LAUNCHER=adb`); the real design does this through the gate and a container.
- **Runtime layers.** The adb launcher uploads the depthai wheel's aarch64 files once per version
  and the `dai2dai` package when it changed.
- **C++ custom nodes, reattach, and message types other than ProtoSerializable ones and `Buffer`.**

## API

```python
import depthai as dai
import dai2dai
from nodes import FrameStats            # custom nodes live in a module of the app folder

with dai2dai.Pipeline(False) as p:
    a = p.addDevice("10.12.163.215")              # launched
    b = p.addDevice("10.12.163.220", wait=True)   # self-started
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

On a HIL session container with OAK4 devices on USB (adb) and the network: copy this folder to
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
- `dai2dai/launch.py`: the gate stand-ins (`adb`, `local`).
