"""Zero-shot edge sources besides PiDiNet, each mapped to an edge-probability-like map in [0, 1]
on the same grid as infer_occ.py (written as the probe's ridge:<dir> .f32 files).

- teed: TEED (MIT, BIPED checkpoint 5/5_model.pth), sigmoid of the fused output.
- segformer: SegFormer-B0 ADE20K (NVIDIA SegFormer licence, non-commercial; ONNX export by
  Xenova). Class probabilities grouped into sky / water / everything else; edge = gradient
  magnitude of the group probabilities (region boundaries: skyline, shoreline).
- dav2abs: Depth Anything V2-S relative disparity (precomputed by the autocp agent) with an
  absolute discontinuity rule like the oracle's: |grad log disparity| / ln(1.15), clamped.
"""
import os, sys
import numpy as np
import torch

TEED = "/tank/data/scratch/autocp2/ext/teed/repo"
SEG = "/tank/data/scratch/autocp2/ext/segformer/model.onnx"
DAV2 = "/tank/data/scratch/autocp/learned/maps/dav2s"
SKY, WATER = [2], [21, 26, 60, 128]  # ADE20K ids after reduce_labels (sky, water, sea, river, lake)


class Teed:
    def __init__(self):
        # TEED's `utils` is a namespace package, so PiDiNet's utils.py (also on sys.path)
        # shadows it, and its img_processing needs cv2/kornia/skimage. ted.py only needs the
        # two smish files and count_parameters: register those modules by hand.
        import types, importlib.util
        for k in [k for k in sys.modules if k == "utils" or k.startswith("utils.")]:
            del sys.modules[k]
        for name in ("utils", "utils.AF"):
            sys.modules[name] = types.ModuleType(name)
        for name in ("Fsmish", "Xsmish"):
            spec = importlib.util.spec_from_file_location(f"utils.AF.{name}", f"{TEED}/utils/AF/{name}.py")
            mod = importlib.util.module_from_spec(spec)
            sys.modules[f"utils.AF.{name}"] = mod
            setattr(sys.modules["utils.AF"], name, mod)
            spec.loader.exec_module(mod)
        ip = types.ModuleType("utils.img_processing")
        ip.count_parameters = lambda m: sum(p.numel() for p in m.parameters())
        sys.modules["utils.img_processing"] = ip
        sys.path.insert(0, TEED)
        from ted import TED
        self.m = TED()
        self.m.load_state_dict(torch.load(f"{TEED}/checkpoints/BIPED/5/5_model.pth", map_location="cpu"))
        self.m.eval()
        self.nbytes = 4 * sum(p.numel() for p in self.m.parameters())

    def __call__(self, rgb01, _id):
        x = rgb01[:, :, ::-1] * 255.0 - np.array([103.939, 116.779, 123.68], np.float32)
        x = torch.from_numpy(x.transpose(2, 0, 1).copy())[None].float()
        with torch.no_grad():
            return torch.sigmoid(self.m(x)[-1])[0, 0].numpy()


class Segformer:
    def __init__(self):
        import onnxruntime as ort
        o = ort.SessionOptions()
        o.intra_op_num_threads = 1
        o.inter_op_num_threads = 1
        o.log_severity_level = 3
        self.s = ort.InferenceSession(SEG, o, providers=["CPUExecutionProvider"])
        self.nbytes = os.path.getsize(SEG)

    def probs(self, rgb01):
        from PIL import Image
        h, w = rgb01.shape[:2]
        x = np.asarray(Image.fromarray((rgb01 * 255).astype(np.uint8)).resize((512, 512), Image.BILINEAR), np.float32) / 255.0
        x = ((x - [0.485, 0.456, 0.406]) / [0.229, 0.224, 0.225]).astype(np.float32).transpose(2, 0, 1)[None]
        logits = self.s.run(None, {self.s.get_inputs()[0].name: x})[0][0]  # 150 x 128 x 128
        p = np.exp(logits - logits.max(0))
        p /= p.sum(0)
        groups = np.stack([p[SKY].sum(0), p[WATER].sum(0)])
        groups = np.concatenate([groups, 1 - groups.sum(0, keepdims=True)])
        t = torch.nn.functional.interpolate(torch.from_numpy(groups)[None].float(), size=(h, w), mode="bilinear", align_corners=False)
        return t[0].numpy()

    def __call__(self, rgb01, _id):
        g = self.probs(rgb01)
        mag = np.zeros(g.shape[1:], np.float32)
        for c in g:
            gy, gx = np.gradient(c)
            mag = np.maximum(mag, np.hypot(gx, gy))
        return np.clip(mag / 0.25, 0, 1)


class Dav2Abs:
    nbytes = 99e6

    def __call__(self, rgb01, i):
        b = open(f"{DAV2}/{i}.f32", "rb").read()
        w, h = np.frombuffer(b[:8], "<u4")
        d = np.frombuffer(b[8:], "<f4").reshape(h, w)
        f = np.log(np.maximum(d, d.max() * 1e-3))
        gy, gx = np.gradient(f)
        return np.clip(np.hypot(gx, gy) * 2 / np.log(1.15), 0, 1)  # ~ step per 2 px, like a Sobel / 4 x 2


MODELS = {"teed": Teed, "segformer": Segformer, "dav2abs": Dav2Abs}
