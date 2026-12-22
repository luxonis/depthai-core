"""Run the reference method (Python) on a frame list; per-frame (reset + run) or as a stream.
   run_py.py <method dir> gpucpu|gpuonly <frames.txt> <outdir> [--stream] [--bench N]"""
import json, os, sys, time, resource
sys.path.insert(0, os.path.abspath(sys.argv[1]))
import numpy as np
import method
mode, lst, out = sys.argv[2], sys.argv[3], sys.argv[4]
method.USE_CPU = mode == "gpucpu"
if "--depth" in sys.argv:
    method.STREAM_DEPTH = method.WAVE_DEPTH = int(sys.argv[sys.argv.index("--depth") + 1])
os.makedirs(out, exist_ok=True)
frames = []
for line in open(lst):
    if not line.strip() or line.startswith("#"): continue
    p = line.split()
    frames.append((p[0], np.load(p[1]), np.load(p[2])))
run = method.build()
print("modes", method._modes(), "adreno-device", run.ctx.device_name)
if "--bench" in sys.argv:
    N = int(sys.argv[sys.argv.index("--bench") + 1])
    pairs = [(frames[k % len(frames)][1], frames[k % len(frames)][2], {}) for k in range(N)]
    for _ in run.stream(pairs[:6]): pass
    r0 = resource.getrusage(resource.RUSAGE_SELF); t0 = time.perf_counter()
    for _ in run.stream(pairs): pass
    t1 = time.perf_counter(); r1 = resource.getrusage(resource.RUSAGE_SELF)
    cpu = (r1.ru_utime + r1.ru_stime) - (r0.ru_utime + r0.ru_stime)
    lat = []
    for k in range(20):
        a = time.perf_counter(); run(pairs[k][0], pairs[k][1], {}); lat.append(time.perf_counter() - a)
    print("PYBENCH %s: %.2f ms/frame, cores %.2f, single latency %.1f ms" % (mode, 1e3 * (t1 - t0) / N, cpu / (t1 - t0), 1e3 * np.mean(lat)))
    sys.exit(0)
if "--stream" in sys.argv:
    run.reset()
    for (fid, _, _), (d, c) in zip(frames, run.stream([(l, r, {}) for _, l, r in frames])):
        np.save(f"{out}/{fid}_disp.npy", d); np.save(f"{out}/{fid}_conf.npy", c)
else:
    for fid, l, r in frames:
        run.reset()
        t = time.perf_counter(); d, c = run(l, r, {}); t = time.perf_counter() - t
        np.save(f"{out}/{fid}_disp.npy", d); np.save(f"{out}/{fid}_conf.npy", c)
        print(fid, "%.1f ms valid %.1f %%" % (1e3 * t, 100 * (d > 0).mean()))
