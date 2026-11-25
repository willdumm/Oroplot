"""Edge maps for the probe from a PiDiNet variant (pretrained BSDS or a fine-tuned checkpoint).

usage: python -I infer_occ.py VARIANT CKPT|pretrained IDS_FILE OUT_DIR [--threads 1]
Input grid = the GeoPose3K depth grid downsampled by occlabels.factor_for (as in training).
Writes OUT_DIR/<id>.f32 (u32 w, u32 h, f32 row-major; the probe's ridge:<dir> format): the
MatchED head's crisp map when the checkpoint has one, else PiDiNet's fused map.
Prints per-photo CPU time (forward pass only) and the model's fp32 size.
"""
import os, sys, struct, time
import numpy as np
import torch
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from occlabels import read_pfm_gz, factor_for, photo_path  # noqa: E402
from train_occ import build, to_input  # noqa: E402
from matched import MatchedHead  # noqa: E402

DATA = "/tank/data/scratch/geopose3k/data/geoPose3K_final_publish"


def main():
    variant, ck, ids_file, out = sys.argv[1:5]
    threads = int(sys.argv[sys.argv.index("--threads") + 1]) if "--threads" in sys.argv else 1
    torch.set_num_threads(threads)
    os.makedirs(out, exist_ok=True)
    from zoo import MODELS
    # Zoo models zero-shot; a checkpoint for a trainable zoo model (teed) goes through build().
    zoo = MODELS[variant]() if variant in MODELS and ck == "pretrained" else None
    model, head = (None, None) if zoo else (build(variant, pretrained=(ck == "pretrained")), None)
    if zoo is None and ck != "pretrained":
        sd = torch.load(ck, map_location="cpu", weights_only=False)
        model.load_state_dict(sd["model"])
        if sd.get("head"):
            head = MatchedHead()
            head.load_state_dict(sd["head"])
            head.eval()
    if zoo is None:
        model.eval()
    nbytes = zoo.nbytes if zoo else 4 * (sum(p.numel() for p in model.parameters()) + (sum(p.numel() for p in head.parameters()) if head else 0))
    ids = [l.strip() for l in open(ids_file) if l.strip()]
    times = []
    for i in ids:
        d = os.path.join(DATA, i)
        dh, dw = read_pfm_gz(os.path.join(d, "pinhole", "distance_crop.pfm.gz")).shape
        f = factor_for((dh, dw))
        w, h = dw // f, dh // f
        img = Image.open(photo_path(d)).convert("RGB").resize((dw, dh), Image.BILINEAR).resize((w, h), Image.BOX)
        a = np.asarray(img, np.float32) / 255.0
        ph, pw = (-h) % 16, (-w) % 16
        a = np.pad(a, ((0, ph), (0, pw), (0, 0)), mode="edge")
        x = to_input(a)[None]
        with torch.no_grad():
            t = time.perf_counter()
            if zoo:
                m = zoo(a, i)
            else:
                outs = model(x)
                m = (head(outs[-1]) if head is not None else outs[-1])[0, 0].numpy()
            times.append(time.perf_counter() - t)
        if m.shape[0] >= h + ph and m.shape[1] >= w + pw:
            m = m[:h, :w]
        h, w = m.shape
        if os.environ.get("EDGE_FLOOR") == "1":
            # Remove the background floor (class-balanced losses leave the median at 0.3-0.4):
            # p' = max(0, p - median) / (1 - median), so the background is 0 as in BSDS maps.
            med = float(np.median(m))
            m = np.clip((m - med) / max(1e-6, 1.0 - med), 0.0, 1.0)
        m = np.ascontiguousarray(m).astype("<f4")
        with open(os.path.join(out, i + ".f32"), "wb") as fh:
            fh.write(struct.pack("<II", w, h))
            fh.write(m.tobytes())
    t = np.array(times)
    print(f"{variant} {ck}: {len(t)} photos, {nbytes / 1e6:.2f} MB fp32, forward median {np.median(t):.2f}s "
          f"mean {t.mean():.2f}s ({threads} thread)")


if __name__ == "__main__":
    main()
