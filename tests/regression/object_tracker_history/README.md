# Long-lived ObjectTracker history regression

Long-lived OC-SORT tracks retain observations for their entire lifetime.
`history_observations` is never read, while `history_obs` grows on every update.
The saved `freeze()` state copies the full vector, and `unfreeze()` copies it
again before reconstructing a virtual trajectory. Track age therefore increases
both retained memory and the cost of a loss/reacquisition event.

Reconstruction needs only the last real measurement before the current loss,
the current reacquisition measurement, and the number of missed updates.
The frozen filter already contains the first endpoint in `z`. The fix removes
unused histories and saved copies, retains a missed-update counter, and replays
only the current loss interval. With lifespan 90, a retained track needs at most
91 replay steps. The separate velocity observations map is already bounded
(approximately 301 entries) and remains unchanged. Track IDs are not renewed.

There is a related replay error: the old `unfreeze()` erases the reacquisition
measurement without restoring it after manual replay. Consecutive one-update
loss/reacquisition episodes can consequently span older loss intervals. Using
the frozen endpoint and current interval explicitly corrects this. Predictions
and subsequent associations in those defective sequences can intentionally
change; universal bit-identical associations are not promised.

## Matched device measurements

OAK4-S over USB, Luxonis OS **1.49.1**, DepthAI **3.12.2**. The baseline uses
the released runtime. The patch measurements use a locally rebuilt,
3.12.2-compatible RVC4 executable with the same algorithm change, whose running
device executable hash was verified. These measurements do **not** constitute
a full runtime build/device validation of current `develop`.

Both runs use 25 synthetic objects at 60 input updates/s: **36 minutes static**,
**five minutes motion**, then **five minutes motion with loss/reacquisition**.
The last phase omits each object's detection for 15 of every 120 updates,
staggered across objects. Frames and detections share sequence/timestamp metadata.
The pipeline sends detections to `inputDetections`, matching frames to
`inputDetectionFrame`, and matching frames through ImageManip (BGR888p) to
`inputTrackerFrame`. Requested configuration: `ZERO_TERM_IMAGELESS`, `UNIQUE_ID`,
maximum 200 tracks, lifespan 90, no label filter. RVC4 falls back to
`SHORT_TERM_IMAGELESS` / OC-SORT. A dedicated thread drains a non-blocking host
output queue of size one. No forced track renewal is used in the full runs.

| Metric | Released | Patched |
| --- | ---: | ---: |
| Inputs sent | 165,600 | 165,600 |
| Host outputs delivered | 162,692 | 165,597 |
| Tracker RSS growth | 798.4 MiB | 1.8 MiB |
| Device MemAvailable drop | 807.2 MiB | 25.6 MiB |
| Reacquisition host delivery rate | 50.55/s | 60.00/s |
| Reacquisition processing p95 | 36 ms | <1 ms |
| Reacquisition timestamp latency p95 | 41.93 ms | 9.61 ms |
| Original ID-to-object assignments | retained | retained |

![Matched tracker memory, output-rate and processing measurements](comparison.png)

The first two panels show retained process memory and device MemAvailable.
The third shows **host-delivered** results: device trace completions remain
approximately 60/s overall, but expensive intermittent updates create bursts
and the queue of one overwrites outputs. It is not a measurement of sustained
50.55 device updates/s. The fourth panel shows p95 tracker processing in
five-second bins. Device trace timing has integer-millisecond resolution;
all patched reacquisition timings round to 0 ms, meaning **below 1 ms**.
Device trace/memory phase alignment uses host timestamps and is approximate.
`measurements.json` contains the paired summary values.

Every full-run output was checked for the original ID-to-grid-object assignment:
4,067,300 baseline and 4,139,925 patched tracklets, with no swaps/removals/resets.
Separate 1,000-update spatial-node runs have identical recorded IDs, labels,
ages, statuses, ROIs, 3D coordinates, velocity, and speed. They cover overlapping
objects separated by depth, invalid depth, alternating losses, expiry and
explicit force removal. This compares recorded fields, not complete wire bytes.

## Run the reproduction

Use matching host and device runtime versions. On the measured setup, install
`depthai==3.12.2` and `numpy`; `--expected-version 3.12.2` enforces that SDK.
For current `develop`, build the matching host and RVC4 firmware together using
the repository's normal build instructions. A host-only rebuild that continues
to load the released device package does not exercise the patched device code.

```bash
python tests/regression/object_tracker_history/reproduce.py \
  --device DEVICE_ID --adb-serial ADB_SERIAL --expected-version 3.12.2 \
  --output /tmp/objecttracker-baseline

DEPTHAI_DEVICE_RVC4_FWP=/absolute/path/to/matching/patched-fwp.tar.xz \
python tests/regression/object_tracker_history/reproduce.py \
  --device DEVICE_ID --adb-serial ADB_SERIAL --expected-version 3.12.2 \
  --output /tmp/objecttracker-patched
```

Keep every argument except output directory and package override identical.
The script records IDs/ages/statuses, gaps/latency, tracker traces, process RSS
and MemAvailable. It reads calibration without modifying it. A full run sends
165,600 updates; slow processing can extend wall time. It does not update the OS.
Verify that the running device executable belongs to the intended package.
Do not use a `develop` package with a 3.12.2 host unless their compatibility has
been established separately.

The shorter spatial check consumes each result before sending the next update;
it tests node behavior and is not a throughput benchmark:

```bash
python tests/regression/object_tracker_history/spatial_regression.py \
  --device DEVICE_ID --expected-version 3.12.2 --output /tmp/spatial-baseline
# Repeat with the matching patched FWP override and a different output directory.
```

## Automated coverage and limits

`object_tracker_history_test` is registered with CTest as `onhost;ci`. It drives
the actual OC-SORT implementation directly, checks live retained heap after
200,000 stationary updates, and tests IDs/spatial state through 90-update and
alternating losses. The memory assertion is skipped where live allocator
statistics are unavailable; behavior checks still run.

The new Catch test body was compiled with the complete actual tracker algorithm
and value-only message fixtures: the original code fails the memory assertion,
while the patch passes all 8,244 assertions. This is native algorithm validation,
not a complete SDK/CTest build. Separate native filter and association suites
also passed, including 96 scenarios x 500 updates per source variant and an
UndefinedBehaviorSanitizer run. Full current-`develop` runtime/CTest validation
remains pending CI.

No PoE, live YOLO/camera, overnight, RVC2 device, or OS 1.35.0 validation was
performed. The tests reproduce RAM growth and reacquisition latency/result loss,
not an exact match to every reported timing or memory magnitude. No broad
tracking-accuracy benchmark or universal regression-free claim is made.
