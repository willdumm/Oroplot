//! Log-polar FFT search. About the first camera, yaw is a shift in angle and scale a shift in
//! log radius, so at each lattice position one 2D correlation scores every yaw and scale.
//! Score: weighted L2 misfit with the best height offset and clamped tilts in closed form.
//! Passes on ever finer position lattices: the first ones also drop the points that fit
//! worst, and each finer one scores only positions near the basins of the one before.

use super::*;
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};

type C = Complex<f64>;

/// Yaws per turn; also sets the scale step.
const ANGLES: usize = 64;
/// Lattice steps of the passes, as multiples of the final one.
const STEPS: [f64; 5] = [8.0, 8.0, 4.0, 2.0, 1.0];
/// Before each of this many passes (from the second), points scoring above DROP_ABOVE times
/// the median score are dropped.
const DROPS: usize = 2;
const DROP_ABOVE: f64 = 3.0;
/// A finer pass looks within one of its steps of the previous pass's best basins: this many
/// times the number of first-pass positions.
const PRUNE_FRAC: f64 = 1.5;

struct Fft2 {
    nr: usize,
    na: usize,
    row_f: Arc<dyn Fft<f64>>,
    row_i: Arc<dyn Fft<f64>>,
    col_f: Arc<dyn Fft<f64>>,
    col_i: Arc<dyn Fft<f64>>,
}

impl Fft2 {
    fn new(nr: usize, na: usize) -> Self {
        let mut p = FftPlanner::new();
        Self {
            nr,
            na,
            row_f: p.plan_fft_forward(na),
            row_i: p.plan_fft_inverse(na),
            col_f: p.plan_fft_forward(nr),
            col_i: p.plan_fft_inverse(nr),
        }
    }

    /// Forward 2D transform of row-major [nr][na] `buf` into `out` in transposed layout
    /// [na][nr]; every 1D transform runs batched on contiguous memory.
    fn fwd_t(&self, buf: &mut [C], out: &mut [C], scratch: &mut Vec<C>) {
        let (nr, na) = (self.nr, self.na);
        scratch.resize(self.scratch_len(), C::new(0.0, 0.0));
        self.row_f.process_with_scratch(buf, scratch);
        for r in 0..nr {
            for a in 0..na {
                out[a * nr + r] = buf[r * na + a];
            }
        }
        self.col_f.process_with_scratch(out, scratch);
    }
    /// Inverse of a transposed-layout spectrum, rows 0..rows only, into row-major `out` [rows][na].
    fn inv_rows_t(&self, spec: &mut [C], rows: usize, out: &mut [C], scratch: &mut Vec<C>) {
        let (nr, na) = (self.nr, self.na);
        scratch.resize(self.scratch_len(), C::new(0.0, 0.0));
        self.col_i.process_with_scratch(spec, scratch);
        for r in 0..rows {
            for a in 0..na {
                out[r * na + a] = spec[a * nr + r];
            }
        }
        self.row_i
            .process_with_scratch(&mut out[..rows * na], scratch);
    }
    fn scratch_len(&self) -> usize {
        [&self.row_f, &self.row_i, &self.col_f, &self.col_i]
            .iter()
            .map(|f| f.get_inplace_scratch_len())
            .max()
            .unwrap()
    }
}

/// Distinct basins, best first.
#[allow(clippy::too_many_arguments)]
pub(super) fn run(
    block: &Block,
    pts: &[Vector3<f64>],
    grid: &Grid,
    pos_step: f64,
    radius: f64,
    pitch: f64,
    roll: f64,
    ln_s: (f64, f64),
    log: Log,
) -> Vec<Candidate> {
    let t0 = Instant::now();
    // Each point's weight is divided by its pose-free height-σ inflation √(1 + (along·u_z)²)
    // (Block::inflation without the terrain gradient; u_z needs only gravity).
    let infl: std::collections::HashMap<[u64; 3], f64> = {
        let m0 = block.rotation(&[0.0, pitch, roll, 0.0, 0.0, 0.0, 0.0]);
        let mut v: Vec<([u64; 3], f64)> = block
            .pts
            .iter()
            .map(|pt| {
                let u = (m0 * (pt.p - pt.o)).normalize();
                let a = pt.along * u.z;
                (
                    [pt.p.x.to_bits(), pt.p.y.to_bits(), pt.p.z.to_bits()],
                    (1.0 + a * a).sqrt(),
                )
            })
            .collect();
        let mut s: Vec<f64> = v.iter().map(|x| x.1).collect();
        s.sort_by(f64::total_cmp);
        let med = s.get(s.len() / 2).copied().unwrap_or(1.0);
        for x in &mut v {
            x.1 /= med;
        }
        v.into_iter().collect()
    };
    let inf = |p: &Vector3<f64>| {
        infl.get(&[p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
            .copied()
            .unwrap_or(1.0)
    };
    let mut cur: Vec<Vector3<f64>> = pts.to_vec();
    let pass = |cur: &[Vector3<f64>], st: f64, only: Option<&[(f64, f64)]>| {
        run_l2(
            &inf, block, cur, grid, st, radius, pitch, roll, ln_s, only, log,
        )
    };
    let mut prev_step = pos_step * STEPS[0];
    // The cut grows with the search area.
    let prune_top = {
        let r = (radius / prev_step).floor() as i64;
        let n0 = (-r..=r)
            .flat_map(|y| (-r..=r).map(move |x| (x, y)))
            .filter(|&(x, y)| (x as f64 * prev_step).hypot(y as f64 * prev_step) <= radius)
            .count();
        (PRUNE_FRAC * n0 as f64).ceil() as usize
    };
    let mut basins = pass(&cur, prev_step, None);
    for (it, &m) in STEPS[1..].iter().enumerate() {
        if it < DROPS {
            let sc = point_scores(&inf, block, &cur, grid, &basins, 40);
            let mut idx: Vec<usize> = (0..cur.len()).collect();
            idx.sort_by(|&a, &b| sc[a].total_cmp(&sc[b]));
            let thr = DROP_ABOVE * sc[idx[idx.len() / 2]];
            idx.retain(|&i| sc[i] <= thr);
            cur = idx.into_iter().map(|i| cur[i]).collect();
        }
        let st = pos_step * m;
        let only: Option<Vec<(f64, f64)>> = (st < prev_step).then(|| {
            let mut set = std::collections::BTreeSet::new();
            for b in basins.iter().take(prune_top) {
                let (bx, by) = ((b.east / st).round() as i64, (b.north / st).round() as i64);
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let (ix, iy) = (bx + dx, by + dy);
                        if (ix as f64 * st).hypot(iy as f64 * st) <= radius {
                            set.insert((ix, iy));
                        }
                    }
                }
            }
            set.into_iter()
                .map(|(ix, iy)| (ix as f64 * st, iy as f64 * st))
                .collect()
        });
        basins = pass(&cur, st, only.as_deref());
        prev_step = st;
    }
    say!(
        log,
        "fft: {} of {} pts in {:.2} s; {} basins",
        cur.len(),
        pts.len(),
        t0.elapsed().as_secs_f64(),
        basins.len()
    );
    basins
}

/// Median over the first `n` basins of each point's weighted misfit (minus the pose's median).
fn point_scores(
    inf: &dyn Fn(&Vector3<f64>) -> f64,
    block: &Block,
    pts: &[Vector3<f64>],
    grid: &Grid,
    basins: &[Candidate],
    n: usize,
) -> Vec<f64> {
    let w: Vec<f64> = pts
        .iter()
        .map(|p| block.median_dist / (p - block.path_centre).norm().max(1e-9) / inf(p))
        .collect();
    let cols: Vec<Vec<f64>> = basins
        .iter()
        .take(n)
        .map(|c| {
            let x = c.x();
            let m = block.rotation(&x);
            let r: Vec<f64> = pts
                .iter()
                .map(|p| {
                    let q = block.place(&x, p, &m);
                    grid.at(q.x, q.y).map_or(f64::NAN, |h| q.z - h)
                })
                .collect();
            let mut s: Vec<f64> = r.iter().copied().filter(|x| x.is_finite()).collect();
            s.sort_by(f64::total_cmp);
            let med = s.get(s.len() / 2).copied().unwrap_or(0.0);
            r.iter()
                .zip(&w)
                .map(|(x, w)| ((x - med) * w).abs())
                .collect()
        })
        .collect();
    (0..pts.len())
        .map(|i| {
            let mut v: Vec<f64> = cols
                .iter()
                .map(|c| c[i])
                .filter(|x| x.is_finite())
                .collect();
            if v.is_empty() {
                return f64::INFINITY;
            }
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        })
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn run_l2(
    inf: &dyn Fn(&Vector3<f64>) -> f64,
    block: &Block,
    pts: &[Vector3<f64>],
    grid: &Grid,
    pos_step: f64,
    radius: f64,
    pitch: f64,
    roll: f64,
    ln_s: (f64, f64),
    only: Option<&[(f64, f64)]>,
    log: Log,
) -> Vec<Candidate> {
    let t0 = Instant::now();
    let na = ANGLES;
    let dth = std::f64::consts::TAU / na as f64;
    let drho = dth;

    // Points at yaw 0, scale 1, offset 0; check that yaw turns them about the vertical.
    let x0 = [0.0, pitch, roll, 0.0, 0.0, 0.0, 0.0];
    let m0 = block.rotation(&x0);
    let q: Vec<Vector3<f64>> = pts.iter().map(|p| block.place(&x0, p, &m0)).collect();
    let x1 = [10.0, pitch, roll, 0.0, 0.0, 0.0, 0.0];
    let m1 = block.rotation(&x1);
    let (a, b) = (q[0], block.place(&x1, &pts[0], &m1));
    let dphi = ((b.y.atan2(b.x) - a.y.atan2(a.x)).to_degrees() + 540.0).rem_euclid(360.0) - 180.0;
    say!(
        log,
        "fft: +10° yaw turns a point by {dphi:.4}° about up; dz {:.2e}, dr {:.2e}",
        b.z - a.z,
        b.xy().norm() - a.xy().norm()
    );
    let yaw_per_rad = 10.0 / dphi.to_radians(); // degrees of yaw per radian of math angle

    // Weights as in the grid search (before the per-scale factor), squared for L2.
    let mut kept: Vec<(f64, f64, f64, f64, f64)> = Vec::new(); // (ln r, angle, W, z, r)
    let mut rs: Vec<f64> = q.iter().map(|p| p.xy().norm()).collect();
    rs.sort_by(f64::total_cmp);
    let r_lo = rs[rs.len() / 50].max(1e-9);
    let r_hi = *rs.last().unwrap();
    for (p, v) in pts.iter().zip(&q) {
        let r = v.xy().norm();
        if r < r_lo {
            continue;
        }
        let w = block.median_dist / (p - block.path_centre).norm().max(1e-9) / inf(p);
        kept.push((r.ln(), v.y.atan2(v.x), w * w, v.z, r));
    }
    let nr_pts = ((r_hi / r_lo).ln() / drho).ceil() as usize + 1;
    let ns = ((ln_s.1 - ln_s.0) / drho).ceil() as usize + 1;
    let nr = (nr_pts + ns).next_power_of_two();
    let f2 = Fft2::new(nr, na);
    let zero = C::new(0.0, 0.0);
    let mut fa = vec![zero; nr * na];
    let mut fb = vec![zero; nr * na];
    let mut fc = vec![zero; nr * na];
    let mut fs_ = vec![zero; nr * na];
    // Plane-fit constants: Σ W r cosφ, Σ W r sinφ, Σ W r z cosφ, Σ W r z sinφ, Σ W r², Σ W r² cos2φ, Σ W r² sin2φ.
    let (mut src, mut srs, mut szc, mut szs, mut q0, mut qc2, mut qs2) =
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for &(_, ang, w, z, r) in &kept {
        let (sn, cn) = ang.sin_cos();
        src += w * r * cn;
        srs += w * r * sn;
        szc += w * r * z * cn;
        szs += w * r * z * sn;
        q0 += w * r * r;
        qc2 += w * r * r * (2.0 * ang).cos();
        qs2 += w * r * r * (2.0 * ang).sin();
    }
    let (mut sw, mut swz, mut swz2) = (0.0, 0.0, 0.0);
    for &(lr, ang, w, z, r) in &kept {
        let ir = ((lr - r_lo.ln()) / drho).round() as usize;
        let ia = ((ang / dth).round() as i64).rem_euclid(na as i64) as usize;
        fa[ir * na + ia].re += w;
        fb[ir * na + ia].re += w * z;
        fc[ir * na + ia].re += w * r * ang.cos();
        fs_[ir * na + ia].re += w * r * ang.sin();
        sw += w;
        swz += w * z;
        swz2 += w * z * z;
    }
    let mut scr = Vec::new();
    for f in [&mut fa, &mut fb, &mut fc, &mut fs_] {
        let mut t = vec![zero; nr * na];
        f2.fwd_t(f, &mut t, &mut scr);
        *f = t;
    }
    for v in fa
        .iter_mut()
        .chain(fb.iter_mut())
        .chain(fc.iter_mut())
        .chain(fs_.iter_mut())
    {
        *v = v.conj();
    }

    // Lattice positions.
    let k = (radius / pos_step).ceil() as i64;
    let mut pos = Vec::new();
    for iy in -k..=k {
        for ix in -k..=k {
            let (e, n) = (ix as f64 * pos_step, iy as f64 * pos_step);
            if only.is_none() && e.hypot(n) <= radius {
                pos.push((e, n));
            }
        }
    }
    if let Some(o) = only {
        pos = o.to_vec();
    }
    let rho0 = r_lo.ln() + ln_s.0;
    let rad: Vec<f64> = (0..nr).map(|m| (rho0 + m as f64 * drho).exp()).collect();
    // Off-grid samples take the nearest grid edge's height: one fixed height for all would let
    // off-grid corners fit like flat sea.
    let lim = grid.half - 1e-6 * grid.half;
    let hi = -grid.half + (grid.n - 1) as f64 * grid.step - 1e-6 * grid.half;
    let cs: Vec<(f64, f64)> = (0..na)
        .map(|b| ((b as f64 * dth).cos(), (b as f64 * dth).sin()))
        .collect();
    let mid_ls = 0.5 * (block.ln_scale.0 + block.ln_scale.1);
    let norm = 1.0 / (nr * na) as f64;
    let bucket = (12.0f64.to_radians() / dth).round().max(1.0) as usize;
    // Per (scale, yaw): sin, cos and the plane fit's normal matrix and inverse (position-free).
    let tab: Vec<(f64, f64, Matrix3<f64>, Option<Matrix3<f64>>)> = (0..ns * na)
        .map(|i| {
            let (kk, j) = (i / na, i % na);
            let s = (ln_s.0 + kk as f64 * drho).exp();
            let (st, ct) = (j as f64 * dth).sin_cos();
            let (s2, c2) = (2.0 * j as f64 * dth).sin_cos();
            let a01 = s * (ct * srs + st * src);
            let a02 = s * (ct * src - st * srs);
            let k2 = qc2 * c2 - qs2 * s2;
            let a11 = s * s * (q0 - k2) / 2.0;
            let a22 = s * s * (q0 + k2) / 2.0;
            let a12 = s * s * (qs2 * c2 + qc2 * s2) / 2.0;
            let am = Matrix3::new(sw, a01, a02, a01, a11, a12, a02, a12, a22);
            (st, ct, am, am.try_inverse())
        })
        .collect();
    let t_prep = t0.elapsed().as_secs_f64();

    let mut cands: Vec<Candidate> = {
        pos.par_iter()
            .map_init(
                || {
                    let v = || vec![zero; nr * na];
                    (v(), v(), v(), v(), v(), v(), v(), v(), Vec::new())
                },
                |ws, &(e, n)| {
                    let ws = &mut *ws;
                    let (d, t) = (&mut ws.0, &mut ws.1);
                    let (p1, p2, p3) = (&mut ws.2, &mut ws.3, &mut ws.4);
                    let (o1, o2, o3, scr) = (&mut ws.5, &mut ws.6, &mut ws.7, &mut ws.8);
                    d.fill(zero);
                    for m in 0..nr {
                        // Only the rows a point can reach.
                        if m >= nr_pts + ns {
                            break;
                        }
                        for (b, &(c, s)) in cs.iter().enumerate() {
                            let (x, y) = (e + rad[m] * c, n + rad[m] * s);
                            let h = grid.at(x.clamp(-lim, hi), y.clamp(-lim, hi)).unwrap_or(0.0);
                            d[m * na + b] = C::new(h, h * h);
                        }
                    }
                    // d + i d2 in one transform; split with Hermitian symmetry. Products of real
                    // signals' spectra are packed in pairs (x + i y) so each inverse gives two outputs,
                    // and only the ns rows the scale loop reads are inverted along angle.
                    f2.fwd_t(d, t, scr);
                    let half = C::new(0.5, 0.0);
                    let iu = C::new(0.0, 1.0);
                    for b in 0..na {
                        let bb = (na - b) % na;
                        for m in 0..nr {
                            let mm = (nr - m) % nr;
                            let i = b * nr + m;
                            let (z, zc) = (t[i], t[bb * nr + mm].conj());
                            let dd = (z + zc) * half;
                            let dd2 = (z - zc) * C::new(0.0, -0.5);
                            p1[i] = dd * (fa[i] + iu * fb[i]);
                            p2[i] = dd2 * fa[i];
                            p2[i] += iu * dd * fc[i];
                            p3[i] = dd * fs_[i];
                        }
                    }
                    f2.inv_rows_t(p1, ns, o1, scr);
                    f2.inv_rows_t(p2, ns, o2, scr);
                    f2.inv_rows_t(p3, ns, o3, scr);
                    // Best (scale) per yaw bucket.
                    let mut best: Vec<Option<Candidate>> = vec![None; na.div_ceil(bucket)];
                    for kk in 0..ns {
                        let ls = ln_s.0 + kk as f64 * drho;
                        let s = ls.exp();
                        let wf = (mid_ls - ls).exp();
                        for j in 0..na {
                            let i = kk * na + j;
                            let (cad, cbd, cad2) =
                                (o1[i].re * norm, o1[i].im * norm, o2[i].re * norm);
                            let swd2 = s * s * swz2 - 2.0 * s * cbd + cad2;
                            let b0 = s * swz - cad;
                            let (c, h) = {
                                let (st, ct, am, ainv) = &tab[i];
                                let (st, ct) = (*st, *ct);
                                let (ccv, csv) = (o2[i].im * norm, o3[i].re * norm);
                                let b1 = s * s * (ct * szs + st * szc) - s * (ct * csv + st * ccv);
                                let b2 = s * s * (ct * szc - st * szs) - s * (ct * ccv - st * csv);
                                let (a01, a02) = (am[(0, 1)], am[(0, 2)]);
                                let bv = Vector3::new(b0, b1, b2);
                                let p = ainv.map_or(Vector3::new(b0 / sw, 0.0, 0.0), |m| m * bv);
                                let (p1, p2) = (
                                    p[1].clamp(-MAX_TILT, MAX_TILT),
                                    p[2].clamp(-MAX_TILT, MAX_TILT),
                                );
                                let p = Vector3::new((b0 - a01 * p1 - a02 * p2) / sw, p1, p2);
                                (swd2 - 2.0 * p.dot(&bv) + p.dot(&(am * p)), p[0])
                            };
                            let rms = (c.max(0.0) / sw).sqrt() * wf;
                            let slot = &mut best[j / bucket];
                            if slot.as_ref().is_none_or(|b| rms < b.cost) {
                                let yaw = j as f64 * dth * yaw_per_rad;
                                *slot =
                                    Some(Candidate::new(&[yaw, pitch, roll, ls, e, n, -h], rms));
                            }
                        }
                    }
                    best.into_iter().flatten().collect::<Vec<_>>()
                },
            )
            .flat_map_iter(|v| v)
            .collect()
    };
    let t_scan = t0.elapsed().as_secs_f64();
    cands.sort_by(|p, q| p.cost.total_cmp(&q.cost));
    let n_eval = pos.len() * ns * na;
    let t_sort = t0.elapsed().as_secs_f64();
    let basins = distinct(cands, 600.0, 12.0, 5000);
    say!(log,
        "fftpass: scan {t_scan:.2} sort {t_sort:.2}; {} positions × {ns} scales × {na} yaws = {n_eval} poses ({} pts, image {nr}×{na}) in {:.2} s (prep {t_prep:.2} s); {} basins",
        pos.len(),
        kept.len(),
        t0.elapsed().as_secs_f64(),
        basins.len()
    );
    basins
}
