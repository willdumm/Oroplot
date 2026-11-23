"""Value distribution of edge-map dirs (.f32 ridge maps): quantiles pooled over the photos."""
import sys, glob
import numpy as np

for d in sys.argv[1:]:
    v = []
    for f in sorted(glob.glob(f"{d}/*.f32"))[:20]:
        b = open(f, "rb").read()
        v.append(np.frombuffer(b[8:], "<f4"))
    v = np.concatenate(v)
    q = np.quantile(v, [0.5, 0.9, 0.99, 0.999, 1.0])
    print(d.rsplit("/", 1)[-1], " ".join(f"{x:.3f}" for x in q), f"frac>0.5 {np.mean(v > 0.5):.4f}")
