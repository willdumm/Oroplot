"""Fine-tune PiDiNet (tiny / small / full) on GeoPose3K occlusion-edge labels, optionally with
a MatchED-style crisp-edge head (re-implemented from the paper, arXiv 2602.20689; the
MatchED repository has no licence, so none of its code is used).

usage: python -I train_occ.py --variant tiny|small|full [--matched] --iters N --out DIR

CPU only, 2 threads, data streamed from disk (train/data/<id>.jpg + .png, see occlabels.py).
Keeps DIR/last.pth and DIR/best.pth (by validation loss).
"""
import argparse, os, sys, time, random, math
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/tank/data/scratch/autocp2/ext/pidinet/repo")
import importlib  # noqa: E402
P = importlib.import_module("models.pidinet")  # PiDiNet (MIT + research-use note)
from matched import MatchedHead, matched_target  # noqa: E402

ROOT = "/tank/data/scratch/autocp2"
CKPT = {"tiny": "table5_pidinet-tiny.pth", "small": "table5_pidinet-small.pth", "full": "table5_pidinet.pth"}
CTOR = {"tiny": P.pidinet_tiny, "small": P.pidinet_small, "full": P.pidinet}
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


class A:  # PiDiNet constructor args (BSDS table-5 models)
    config, sa, dil = "carv4", True, True


class TeedNet(nn.Module):
    """TEED (MIT, BIPED weights) behind PiDiNet's interface: ImageNet-normalised RGB in,
    list of sigmoid maps out (the last is the fused one)."""

    def __init__(self):
        super().__init__()
        from zoo import Teed
        self.m = Teed().m
        self.register_buffer("mean", torch.tensor(MEAN).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor(STD).view(1, 3, 1, 1))
        self.register_buffer("bgr", torch.tensor([103.939, 116.779, 123.68]).view(1, 3, 1, 1))

    def forward(self, x):
        x = (x * self.std + self.mean).flip(1) * 255.0 - self.bgr
        return [torch.sigmoid(o) for o in self.m(x)]


def build(variant, pretrained=True):
    if variant == "teed":
        return TeedNet()  # always starts from the BIPED weights
    m = CTOR[variant](A)
    if pretrained:
        sd = torch.load(f"{ROOT}/ext/pidinet/repo/trained_models/{CKPT[variant]}", map_location="cpu", weights_only=False)
        sd = sd.get("state_dict", sd)
        m.load_state_dict({k.replace("module.", ""): v for k, v in sd.items()})
    return m


def load_pair(i):
    img = np.asarray(Image.open(f"{ROOT}/train/data/{i}.jpg").convert("RGB"), np.float32) / 255.0
    lab = np.asarray(Image.open(f"{ROOT}/train/data/{i}.png"), np.uint8)
    return img, lab


def to_input(img):
    return torch.from_numpy(((img - MEAN) / STD).transpose(2, 0, 1).copy())


def batch(ids, bs, crop, rng):
    xs, ys = [], []
    while len(xs) < bs:
        img, lab = load_pair(rng.choice(ids))
        h, w = lab.shape
        if h < crop or w < crop:
            continue
        # Bias crops to contain edges: try a few, keep the one with the most positives.
        best = None
        for _ in range(4):
            y0, x0 = rng.randrange(h - crop + 1), rng.randrange(w - crop + 1)
            n = int((lab[y0:y0 + crop, x0:x0 + crop] == 1).sum())
            if best is None or n > best[0]:
                best = (n, y0, x0)
        _, y0, x0 = best
        im, lb = img[y0:y0 + crop, x0:x0 + crop], lab[y0:y0 + crop, x0:x0 + crop]
        if rng.random() < 0.5:
            im, lb = im[:, ::-1], lb[:, ::-1]
        im = np.clip(im * rng.uniform(0.8, 1.2) + rng.uniform(-0.08, 0.08), 0, 1)  # photometric jitter
        xs.append(to_input(im))
        ys.append(torch.from_numpy(lb.astype(np.float32).copy()))
    return torch.stack(xs), torch.stack(ys)[:, None]


def rcf_loss(pred, lab, beta=1.1):
    """PiDiNet's weighted BCE (RCF): label 2 = ignore."""
    pos = (lab == 1).float()
    neg = (lab == 0).float()
    npos, nneg = pos.sum(), neg.sum()
    w = pos * (nneg / (npos + nneg)) + neg * (beta * npos / (npos + nneg))
    return F.binary_cross_entropy(pred.clamp(1e-6, 1 - 1e-6), pos, weight=w, reduction="sum")


def forward(model, head, x):
    outs = model(x)  # side outputs + fused (last), all sigmoid
    crisp = head(outs[-1]) if head is not None else None
    return outs, crisp


def loss_fn(outs, crisp, lab, use_head, tau_d, tau_c, alpha):
    lf = sum(rcf_loss(o, lab) for o in outs)
    lm = torch.zeros(())
    if use_head:
        tgt = torch.from_numpy(np.stack([
            matched_target(crisp[b, 0].detach().numpy(), lab[b, 0].numpy() == 1, tau_d, tau_c, alpha)
            for b in range(crisp.shape[0])])[:, None].astype(np.float32))
        lab_m = torch.where(lab == 2, torch.where(tgt > 0, torch.ones_like(lab), lab), tgt)  # ignore band unless matched
        lm = rcf_loss(crisp, lab_m)
    return lf, lm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", required=True, choices=list(CKPT) + ["teed"])
    ap.add_argument("--matched", action="store_true")
    ap.add_argument("--iters", type=int, default=2000)
    ap.add_argument("--bs", type=int, default=4)
    ap.add_argument("--crop", type=int, default=320)
    ap.add_argument("--lr", type=float, default=5e-4)
    ap.add_argument("--threads", type=int, default=2)
    ap.add_argument("--tau-d", type=int, default=4)
    ap.add_argument("--tau-c", type=float, default=0.1)
    ap.add_argument("--alpha", type=float, default=20.0)
    ap.add_argument("--beta", type=float, default=1.0)
    ap.add_argument("--val-every", type=int, default=250)
    ap.add_argument("--init", default=None, help="start from this checkpoint (e.g. a plain fine-tune)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    torch.set_num_threads(a.threads)
    torch.manual_seed(0)
    rng = random.Random(0)
    os.makedirs(a.out, exist_ok=True)
    train_ids = [l.strip() for l in open(f"{ROOT}/train/train_ids.txt") if l.strip()]
    val_ids = [l.strip() for l in open(f"{ROOT}/train/val_ids.txt") if l.strip()][:20]
    excluded = {l.strip() for l in open(f"{ROOT}/train/excluded_ids.txt") if l.strip()}
    assert not (set(train_ids) | set(val_ids)) & excluded, "bench case in training data"
    model = build(a.variant)
    head = MatchedHead() if a.matched else None
    if a.init:
        sd = torch.load(a.init, map_location="cpu", weights_only=False)
        model.load_state_dict(sd["model"])
    params = list(model.parameters()) + (list(head.parameters()) if head else [])
    opt = torch.optim.Adam(params, lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda it: 0.5 * (1 + math.cos(math.pi * it / a.iters)))
    nparam = sum(p.numel() for p in model.parameters())
    print(f"variant {a.variant} params {nparam} matched {a.matched} head params "
          f"{sum(p.numel() for p in head.parameters()) if head else 0} train {len(train_ids)} val {len(val_ids)}", flush=True)
    # MatchED schedule: the head joins after the base has trained alone for half the run
    # (unless the base starts from a fine-tuned checkpoint).
    head_from = 0 if (a.init or not a.matched) else a.iters // 2
    best, t0, run = float("inf"), time.time(), []
    for it in range(1, a.iters + 1):
        model.train()
        use_head = head is not None and it > head_from
        if head is not None:
            head.train()
        x, y = batch(train_ids, a.bs, a.crop, rng)
        outs, crisp = forward(model, head if use_head else None, x)
        lf, lm = loss_fn(outs, crisp, y, use_head, a.tau_d, a.tau_c, a.alpha)
        loss = (lf + a.beta * lm) / a.bs
        opt.zero_grad()
        loss.backward()
        opt.step()
        sched.step()
        run.append((lf.item() / a.bs, lm.item() / a.bs))
        if it % 25 == 0:
            r = np.mean(run, axis=0)
            run = []
            print(f"it {it} lf {r[0]:.1f} lm {r[1]:.1f} lr {sched.get_last_lr()[0]:.2e} {time.time() - t0:.0f}s", flush=True)
        if it % a.val_every == 0 or it == a.iters:
            v = validate(model, head if use_head else None, val_ids, a)
            state = {"model": model.state_dict(), "head": head.state_dict() if head else None,
                     "variant": a.variant, "it": it, "val": v, "args": vars(a)}
            torch.save(state, f"{a.out}/last.pth")
            if v < best and (head is None or use_head):
                best = v
                torch.save(state, f"{a.out}/best.pth")
            import resource
            print(f"val it {it} loss {v:.1f} best {best:.1f} maxrss {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6:.2f} GB", flush=True)
    print(f"done {time.time() - t0:.0f}s")


@torch.no_grad()
def validate(model, head, ids, a):
    model.eval()
    if head is not None:
        head.eval()
    tot = 0.0
    for i in ids:
        img, lab = load_pair(i)
        h, w = (lab.shape[0] // 16) * 16, (lab.shape[1] // 16) * 16
        x = to_input(img[:h, :w])[None]
        y = torch.from_numpy(lab[:h, :w].astype(np.float32))[None, None]
        outs, crisp = forward(model, head, x)
        if head is None:
            tot += rcf_loss(outs[-1], y).item()
        else:
            # validate the crisp map against the plain labels (MatchED target needs a model)
            tot += rcf_loss(crisp, y).item()
    return tot / len(ids)


if __name__ == "__main__":
    main()
