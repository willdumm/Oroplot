"""Training / exclusion split for occlusion-edge fine-tuning.
Excluded: every held-out id (fnv1a % 5 == 0, as geopose3k.rs is_heldout) and every
gp-ground id that appears in any bench/probe CSV under /tank/data/scratch, plus learned/dev_ids.txt.
Writes train_ids.txt, val_ids.txt (small slice of train-eligible ids for monitoring), excluded_ids.txt."""
import csv, glob, os, sys, random
DATA = "/tank/data/scratch/geopose3k/data/geoPose3K_final_publish"
OUT = sys.argv[1]

def fnv1a(s):
    h = 0xcbf29ce484222325
    for b in s.encode():
        h = ((h ^ b) * 0x100000001b3) & 0xFFFFFFFFFFFFFFFF
    return h

ids = sorted(d for d in os.listdir(DATA) if os.path.isfile(f"{DATA}/{d}/pinhole/distance_crop.pfm.gz"))
bench = set()
nfiles = 0
for f in glob.glob("/tank/data/scratch/**/*.csv", recursive=True):
    try:
        with open(f) as fh:
            r = csv.DictReader(fh)
            if not r.fieldnames or "id" not in r.fieldnames:
                continue
            got = {row["id"] for row in r}
            if len(got) > 400:  # whole-dataset tables (e.g. geopose3k-terrain-px.csv), not bench cases
                print("skip", f, len(got))
                continue
            nfiles += 1
            bench |= got
    except Exception:
        pass
bench |= {l.strip() for l in open("/tank/data/scratch/autocp/learned/dev_ids.txt") if l.strip()}
held = {i for i in ids if fnv1a(i) % 5 == 0}
excl = held | (bench & set(ids))
elig = [i for i in ids if i not in excl]
random.Random(0).shuffle(elig)
val, train = sorted(elig[:60]), sorted(elig[60:])
os.makedirs(OUT, exist_ok=True)
for n, v in [("train_ids.txt", train), ("val_ids.txt", val), ("excluded_ids.txt", sorted(excl))]:
    open(f"{OUT}/{n}", "w").write("\n".join(v) + "\n")
print(f"ids with depth {len(ids)}; csv files {nfiles}; bench gp ids {len(bench & set(ids))} "
      f"(of which heldout {len(bench & held)}); heldout {len(held)}; excluded {len(excl)}; train {len(train)}; val {len(val)}")

# Second guard: no training photo within NEAR_M of any bench case (same viewpoint, same scene).
import math
NEAR_M = 1000.0
def pos(i):
    l = open(f"{DATA}/{i}/info.txt").read().split("\n")
    return float(l[2]), float(l[3])
bp = [pos(i) for i in sorted(bench & set(ids))]
def near(i):
    la, lo = pos(i)
    for bl, bo in bp:
        dy = (la - bl) * 111320.0
        dx = (lo - bo) * 111320.0 * math.cos(math.radians(la))
        if dx * dx + dy * dy < NEAR_M * NEAR_M:
            return True
    return False
drop = {i for i in elig if near(i)}
train = sorted(set(train) - drop)
val = sorted(set(val) - drop)
excl = sorted(set(excl) | drop)
for n, v in [("train_ids.txt", train), ("val_ids.txt", val), ("excluded_ids.txt", excl)]:
    open(f"{OUT}/{n}", "w").write("\n".join(v) + "\n")
assert not (set(train) | set(val)) & (bench | held)
print(f"dropped {len(drop)} within {NEAR_M:.0f} m of a bench case; final train {len(train)}, val {len(val)}, excluded {len(excl)}")
