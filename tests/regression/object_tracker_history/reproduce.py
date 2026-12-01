#!/usr/bin/env python3
"""Deterministic RVC4 tracker soak. Requires a matching DepthAI host/device runtime and numpy.

The published measurements use DepthAI 3.12.2; --expected-version can enforce it.

Synthetic detector outputs replace YOLO; all tracker nodes execute on device.
Run the identical command/configuration on each OS, changing only --output.
"""
import argparse
import datetime
import hashlib
import json
import math
import os
import pathlib
import subprocess
import threading
import time

import depthai as dai
import numpy as np

p = argparse.ArgumentParser()
p.add_argument('--device', required=True)
p.add_argument('--adb-serial', required=True)
p.add_argument('--output', required=True)
p.add_argument('--expected-version', help='Optionally require the measured SDK version, e.g. 3.12.2')
p.add_argument('--static-seconds', type=float, default=2160)
p.add_argument('--motion-seconds', type=float, default=300)
p.add_argument('--reacquire-seconds', type=float, default=300)
p.add_argument('--recovery-seconds', type=float, default=0)
p.add_argument('--fps', type=float, default=60)
p.add_argument('--objects', type=int, default=25)
p.add_argument('--loss-period', type=int, default=120)
p.add_argument('--missed-updates', type=int, default=15)
p.add_argument('--renew-seconds', type=float, default=0, help='Optional periodic track renewal; zero disables renewal')
p.add_argument('--renew-check-seconds', type=float, default=5)
p.add_argument('--blocking-drain', action='store_true', help='Use blocking queue reads instead of the baseline 1 ms polling consumer')
a = p.parse_args()
if a.expected_version is not None:
    assert dai.__version__ == a.expected_version, dai.__version__
assert a.fps > 0 and 1 <= a.objects <= 25
assert 0 <= a.missed_updates < a.loss_period
static_frames = math.ceil(a.static_seconds*a.fps)
motion_end_frame = static_frames+math.ceil(a.motion_seconds*a.fps)
reacquire_end_frame = motion_end_frame+math.ceil(a.reacquire_seconds*a.fps)
total_frames = reacquire_end_frame+math.ceil(a.recovery_seconds*a.fps)

def phase_for(seq):
    return ('static' if seq < static_frames else 'motion' if seq < motion_end_frame else
            'reacquire' if seq < reacquire_end_frame else 'recovery')

out = pathlib.Path(a.output)
out.mkdir(parents=True, exist_ok=True)
stop = threading.Event()
errors = []

def shell(cmd):
    r = subprocess.run(['adb', '-s', a.adb_serial, 'shell', cmd], capture_output=True, text=True, timeout=15)
    return {'returncode': r.returncode, 'stdout': r.stdout, 'stderr': r.stderr}

def memory():
    with (out / 'memory.jsonl').open('w', buffering=1) as f:
        while not stop.is_set():
            data = shell('cat /proc/uptime; cat /proc/meminfo; '
                         'for d in /proc/[0-9]*; do '
                         'c=$(cat "$d/comm" 2>/dev/null); '
                         'case "$c" in *depthai*|*device*|*gate*) '
                         'echo PROCESS "$d" "$c"; cat "$d/status" 2>/dev/null; '
                         'tr "\\000" " " < "$d/cmdline" 2>/dev/null; echo;; esac; done')
            f.write(json.dumps({'wall': time.time(), 'monotonic': time.monotonic(), **data}) + '\n')
            stop.wait(5)

with dai.Device(dai.DeviceInfo(a.device)) as device:
    device.setLogLevel(dai.LogLevel.TRACE)
    device_log = (out / 'device-log.jsonl').open('w', buffering=1)
    device.addLogCallback(lambda msg: device_log.write(json.dumps({
        'wall': time.time(), 'level': str(msg.level), 'node': str(msg.nodeIdName),
        'payload': msg.payload, 'device_time': {'sec': msg.time.sec, 'nsec': msg.time.nsec},
    })+'\n'))
    device.readCalibration().eepromToJsonFile(str(out / 'calibration.json'))
    (out / 'metadata.json').write_text(json.dumps({
        'arguments': vars(a), 'depthai': dai.__version__, 'device': device.getDeviceName(),
        'id': device.getDeviceId(), 'platform': str(device.getPlatform()),
        'os': shell('cat /etc/os-release'), 'started_wall': time.time(),
        'fwp_override': os.environ.get('DEPTHAI_DEVICE_RVC4_FWP'),
        'fwp_override_sha256': hashlib.sha256(pathlib.Path(os.environ['DEPTHAI_DEVICE_RVC4_FWP']).read_bytes()).hexdigest()
            if os.environ.get('DEPTHAI_DEVICE_RVC4_FWP') else None,
        'tracker': 'ZERO_TERM_IMAGELESS (RVC4 may fall back to SHORT_TERM_IMAGELESS)',
        'id_policy': 'UNIQUE_ID', 'max_objects': 200, 'max_lifespan': 90,
        'workload': f'5x5 grid, sinusoidal motion, {a.missed_updates} missed detections every {a.loss_period} updates',
    }, indent=2))
    with dai.Pipeline(device) as pipeline:
        tracker = pipeline.create(dai.node.ObjectTracker)
        tracker.setRunOnHost(False)
        tracker.setLogLevel(dai.LogLevel.TRACE)
        tracker.setTrackerType(dai.TrackerType.ZERO_TERM_IMAGELESS)
        tracker.setTrackerIdAssignmentPolicy(dai.TrackerIdAssignmentPolicy.UNIQUE_ID)
        tracker.setMaxObjectsToTrack(200)
        tracker.setTrackletMaxLifespan(90)
        manip = pipeline.create(dai.node.ImageManip)
        manip.initialConfig.setFrameType(dai.ImgFrame.Type.BGR888p)
        manip.setMaxOutputFrameSize(320 * 320 * 3)
        manip.out.link(tracker.inputTrackerFrame)
        # Matching frames sent to both paths, as with NN passthrough fan-out.
        fq = manip.inputImage.createInputQueue(maxSize=4, blocking=True)
        dfq = tracker.inputDetectionFrame.createInputQueue(maxSize=4, blocking=True)
        dq = tracker.inputDetections.createInputQueue(maxSize=4, blocking=True)
        cq = tracker.inputConfig.createInputQueue() if a.renew_seconds > 0 else None
        oq = tracker.out.createOutputQueue(maxSize=1, blocking=False)
        for node in pipeline.getAllNodes():
            if node.id != tracker.id and hasattr(node, 'setLogLevel'):
                node.setLogLevel(dai.LogLevel.WARN)
        pipeline.start()
        start = time.monotonic()
        counts = {'sent': 0, 'received': 0}
        live = {'births': {}}

        def drain():
            prev = None
            with (out / 'tracklets.jsonl').open('w', buffering=1) as f:
                while not stop.is_set():
                    msg = oq.get(datetime.timedelta(milliseconds=100)) if a.blocking_drain else oq.tryGet()
                    if msg is None:
                        stop.wait(.001)
                        continue
                    now = time.monotonic()
                    if a.renew_seconds > 0:
                        previous = live['births']
                        live['births'] = {t.id: previous.get(t.id, now) for t in msg.tracklets
                                          if t.status.name != 'REMOVED'}
                    f.write(json.dumps({
                        't': now-start, 'seq': msg.getSequenceNum(),
                        'phase': phase_for(msg.getSequenceNum()),
                        'latency_ms': (dai.Clock.now()-msg.getTimestamp()).total_seconds()*1000,
                        'gap_ms': None if prev is None else (now-prev)*1000,
                        'tracks': [{'id': t.id, 'age': t.age, 'status': t.status.name,
                                    'label': t.label,
                                    'roi': [t.roi.x, t.roi.y, t.roi.width, t.roi.height]}
                                   for t in msg.tracklets],
                    })+'\n')
                    prev = now
                    counts['received'] += 1

        threads = [threading.Thread(target=drain, daemon=True), threading.Thread(target=memory, daemon=True)]
        def renew():
            with (out / 'renewals.jsonl').open('w', buffering=1) as f:
                while not stop.wait(a.renew_check_seconds):
                    now = time.monotonic()
                    ids = [track_id for track_id, born in live['births'].items()
                           if now-born >= a.renew_seconds]
                    if ids:
                        config = dai.ObjectTrackerConfig()
                        config.forceRemoveIDs(ids)
                        cq.send(config)
                        f.write(json.dumps({'t': now-start, 'ids': ids})+'\n')
        if cq is not None:
            threads.append(threading.Thread(target=renew, daemon=True))
        for t in threads:
            t.start()
        data = np.zeros(320*320*3, dtype=np.uint8)
        n = 0
        deadline = start
        total = a.static_seconds+a.motion_seconds+a.reacquire_seconds
        last_report = start
        try:
            while pipeline.isRunning():
                now = time.monotonic()
                elapsed = now-start
                if n >= total_frames:
                    break
                phase = phase_for(n)
                f = dai.ImgFrame()
                f.setType(dai.ImgFrame.Type.BGR888p)
                f.setWidth(320)
                f.setHeight(320)
                f.setTransformation(dai.ImgTransformation(320, 320))
                f.setData(data)
                stamp = dai.Clock.now()
                f.setTimestamp(stamp)
                f.setSequenceNum(n)
                det = dai.ImgDetections()
                det.setTimestamp(stamp)
                det.setSequenceNum(n)
                items = []
                for i in range(a.objects):
                    if phase == 'reacquire' and (n+i*3) % a.loss_period < a.missed_updates:
                        continue
                    shift = 0 if phase == 'static' else .025*math.sin((n-static_frames)/a.fps*2)
                    d = dai.ImgDetection()
                    d.label, d.confidence = 0, .95
                    d.xmin = .04+(i % 5)*.19+shift
                    d.ymin = .04+(i // 5)*.19+shift*.5
                    d.xmax, d.ymax = d.xmin+.1, d.ymin+.1
                    items.append(d)
                det.detections = items
                fq.send(f)
                dfq.send(f)
                dq.send(det)
                n += 1
                counts['sent'] = n
                if now-last_report >= 10:
                    print(json.dumps({'t': elapsed, 'phase': phase, **counts}), flush=True)
                    last_report = now
                deadline += 1/a.fps
                # Absorb normal scheduler jitter, but do not burst after a stall.
                if time.monotonic()-deadline > 1/a.fps:
                    deadline = time.monotonic()
                delay = deadline-time.monotonic()
                if delay > 0:
                    stop.wait(delay)
        finally:
            stop.set()
            for t in threads:
                t.join(timeout=20)
            (out / 'completion.json').write_text(json.dumps({
                'elapsed': time.monotonic()-start, **counts,
                'complete': n >= total_frames,
                'expected_frames': total_frames,
            }, indent=2))
