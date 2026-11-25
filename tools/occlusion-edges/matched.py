"""MatchED-style crisp-edge head and matching-based target, written from the paper's
description (Cetinkaya, Kalkan & Akbas, "MatchED", CVPR 2026, arXiv 2602.20689, CC BY 4.0
text). The official repository carries no licence, so no code is taken from it.

Head: five blocks of Conv3x3 -> ReLU -> GroupNorm on the base model's raw edge map, then a
1x1 conv + sigmoid (about 21K parameters). Target: one-to-one optimal matching between
confident predicted pixels and ground-truth edge pixels with cost
    |dx| + |dy| - alpha * confidence   (only if confidence >= tau_c and distance < tau_d),
matched predicted pixels become 1, unmatched ground-truth pixels stay 1, everything else 0.
"""
import numpy as np
import torch.nn as nn
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import min_weight_full_bipartite_matching


class MatchedHead(nn.Module):
    def __init__(self, width=(16, 32, 32, 16, 16)):
        super().__init__()
        layers, c = [], 1
        for w in width:
            layers += [nn.Conv2d(c, w, 3, padding=1), nn.ReLU(inplace=True), nn.GroupNorm(4, w)]
            c = w
        layers += [nn.Conv2d(c, 1, 1), nn.Sigmoid()]
        self.net = nn.Sequential(*layers)

    def forward(self, x):
        return self.net(x)


def matched_target(pred, gt, tau_d=4, tau_c=0.1, alpha=20.0):
    """pred: HxW confidences in [0, 1]; gt: HxW bool edge pixels. Returns the HxW 0/1 target.

    Sparse formulation: rows = ground-truth pixels, columns = candidate predicted pixels plus
    one private "unmatched" column per ground-truth pixel (cost above any real match), so a
    full matching of the rows always exists; Manhattan distance < tau_d defines the edges.
    """
    h, w = gt.shape
    gy, gx = np.nonzero(gt)
    tgt = np.zeros((h, w), np.float32)
    if len(gy) == 0:
        return tgt
    cand = pred >= tau_c
    cidx = -np.ones((h, w), np.int64)
    cy, cx = np.nonzero(cand)
    cidx[cy, cx] = np.arange(len(cy))
    rows, cols, cost = [], [], []
    shift = alpha + 1.0  # makes every real cost positive (explicit zeros would be dropped)
    for dy in range(-tau_d + 1, tau_d):
        for dx in range(-(tau_d - 1 - abs(dy)), tau_d - abs(dy)):
            yy, xx = gy + dy, gx + dx
            ok = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
            r = np.nonzero(ok)[0]
            c = cidx[yy[ok], xx[ok]]
            keep = c >= 0
            r, c = r[keep], c[keep]
            rows.append(r)
            cols.append(c)
            cost.append(abs(dy) + abs(dx) - alpha * pred[cy[c], cx[c]] + shift)
    ng, nc = len(gy), len(cy)
    rows.append(np.arange(ng))
    cols.append(nc + np.arange(ng))
    cost.append(np.full(ng, tau_d + shift + 1.0))
    m = csr_matrix((np.concatenate(cost), (np.concatenate(rows), np.concatenate(cols))), shape=(ng, nc + ng))
    _, col = min_weight_full_bipartite_matching(m)
    real = col < nc
    tgt[cy[col[real]], cx[col[real]]] = 1.0
    tgt[gy[~real], gx[~real]] = 1.0  # unmatched ground truth keeps its neighbourhood active
    return tgt
