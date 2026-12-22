"""compare.py <ref dir> <test dir> <frames.txt>: per-frame disparity / confidence agreement."""
import sys, numpy as np
ref, tst, lst = sys.argv[1:4]
ids = [l.split()[0] for l in open(lst) if l.strip() and not l.startswith("#")]
worst = 0; worstc = 0
print("%-36s %10s %10s %10s %10s %8s" % ("frame", "bad>0.5px%", "maxdiff", "conf_p99", "conf_max", "valid%"))
for i in ids:
    dr, dt = np.load(f"{ref}/{i}_disp.npy"), np.load(f"{tst}/{i}_disp.npy")
    cr, ct = np.load(f"{ref}/{i}_conf.npy"), np.load(f"{tst}/{i}_conf.npy")
    ad = np.abs(dr - dt); bad = 100 * (ad > 0.5).mean()
    rel = np.abs(cr - ct) / np.maximum(np.abs(cr), 1e-6)
    rel[(cr == 0) & (ct == 0)] = 0
    p99 = np.percentile(rel, 99)
    worst = max(worst, bad); worstc = max(worstc, p99)
    print("%-36s %10.4f %10.3f %10.5f %10.4f %8.2f" % (i, bad, ad.max(), p99, rel.max(), 100 * (dr > 0).mean()))
print("WORST bad>0.5px %.4f %%  conf rel p99 %.5f  -> %s" % (worst, worstc, "PASS" if worst < 0.05 and worstc < 0.05 else "FAIL"))
