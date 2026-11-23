"""Occlusion-edge labels from GeoPose3K depth maps (same rule as autocp_probe.rs oracle_edges).

label = 1 where the NMS-thinned Sobel magnitude of log distance (0.7 px blur, sky = 300 km)
is >= EDGE (0.5, a depth ratio of ~1.15 across a pixel); 2 (ignore) where it is >= WEAK
but < EDGE; 0 elsewhere. Computed on the depth grid, then max-pooled by FACTOR (labels: 1
beats 2 beats 0). The photo is resized to the depth grid, then by 1/FACTOR (area).
"""
import gzip, os, sys
import numpy as np
from PIL import Image
from scipy import ndimage

SKY_M = 300000.0
EDGE, WEAK = 0.5, 0.2


def read_pfm_gz(path):
    with gzip.open(path, "rb") as f:
        data = f.read()
    # header: 3 whitespace-separated tokens after the magic
    parts, pos = [], 0
    while len(parts) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        parts.append(data[pos:end].decode())
        pos = end
    pos += 1
    assert parts[0] == "Pf", parts[0]
    w, h, scale = int(parts[1]), int(parts[2]), float(parts[3])
    arr = np.frombuffer(data[pos:pos + 4 * w * h], dtype="<f4" if scale < 0 else ">f4").reshape(h, w)
    return np.flipud(arr).astype(np.float32)  # PFM rows are bottom-up


def sobel_nms(field, blur=0.7):
    f = ndimage.gaussian_filter(field.astype(np.float32), blur, mode="nearest")
    p = np.pad(f, 1, mode="edge")
    a = lambda dy, dx: p[1 + dy:1 + dy + f.shape[0], 1 + dx:1 + dx + f.shape[1]]
    gx = (a(-1, 1) + 2 * a(0, 1) + a(1, 1)) - (a(-1, -1) + 2 * a(0, -1) + a(1, -1))
    gy = (a(1, -1) + 2 * a(1, 0) + a(1, 1)) - (a(-1, -1) + 2 * a(-1, 0) + a(-1, 1))
    mag = np.hypot(gx, gy)
    mag[0, :] = mag[-1, :] = mag[:, 0] = mag[:, -1] = 0
    with np.errstate(invalid="ignore", divide="ignore"):
        sx = np.where(mag > 0, np.round(gx / mag), 0).astype(int)
        sy = np.where(mag > 0, np.round(gy / mag), 0).astype(int)
    h, w = mag.shape
    yy, xx = np.mgrid[0:h, 0:w]
    y1, x1 = np.clip(yy + sy, 0, h - 1), np.clip(xx + sx, 0, w - 1)
    y2, x2 = np.clip(yy - sy, 0, h - 1), np.clip(xx - sx, 0, w - 1)
    keep = (mag > 0) & (mag >= mag[y1, x1]) & (mag >= mag[y2, x2])
    return np.where(keep, mag, 0)


def labels_from_depth(depth, factor=2):
    d = np.where(np.isfinite(depth) & (depth > 0), depth, SKY_M)
    thin = sobel_nms(np.log(d))
    lab = np.zeros(thin.shape, np.uint8)
    lab[thin >= WEAK] = 2
    lab[thin >= EDGE] = 1
    if factor > 1:
        h, w = (lab.shape[0] // factor) * factor, (lab.shape[1] // factor) * factor
        b = lab[:h, :w].reshape(h // factor, factor, w // factor, factor)
        pos = (b == 1).any(axis=(1, 3))
        ign = (b == 2).any(axis=(1, 3))
        lab = np.where(pos, 1, np.where(ign, 2, 0)).astype(np.uint8)
    return lab


def factor_for(shape, long_side=768):
    """Integer downsampling so the long side is near `long_side` (never upsampled)."""
    return max(1, int(round(max(shape) / long_side)))


def photo_path(d):
    p = os.path.join(d, "photo.jpeg")
    return p if os.path.exists(p) else os.path.join(d, "photo.jpg")


def main():
    ids_file, data, out = sys.argv[1:4]
    fixed = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    os.makedirs(out, exist_ok=True)
    ids = [l.strip() for l in open(ids_file) if l.strip()]
    pos_frac = []
    for k, i in enumerate(ids):
        if os.path.exists(f"{out}/{i}.png"):
            continue
        d = os.path.join(data, i)
        depth = read_pfm_gz(os.path.join(d, "pinhole", "distance_crop.pfm.gz"))
        factor = fixed or factor_for(depth.shape)
        lab = labels_from_depth(depth, factor)
        img = Image.open(photo_path(d)).convert("RGB").resize((depth.shape[1], depth.shape[0]), Image.BILINEAR)
        img = img.resize((lab.shape[1], lab.shape[0]), Image.BOX)
        img.save(f"{out}/{i}.jpg", quality=95)
        Image.fromarray(lab).save(f"{out}/{i}.png")
        pos_frac.append((lab == 1).mean())
        if k % 100 == 0:
            print(k, i, lab.shape, f"pos {pos_frac[-1]:.4f}", flush=True)
    if pos_frac:
        print(f"done {len(pos_frac)} new; mean positive fraction {np.mean(pos_frac):.4f}")


if __name__ == "__main__":
    main()
