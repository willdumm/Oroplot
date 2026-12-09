//! THROWAWAY prototype (env SFM_FFT=1): log-polar FFT search. About the first camera, yaw is a
//! shift in angle and scale a shift in log radius, so at each lattice position one 2D
//! correlation scores every yaw and scale. Score: weighted L2 misfit with the best height
//! offset in closed form. Writes fft.tsv (distinct basins, best first).

use super::*;
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};

type C = Complex<f64>;

static PROF: [std::sync::atomic::AtomicU64; 3] =
    [const { std::sync::atomic::AtomicU64::new(0) }; 3];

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
    /// In place, row-major [nr][na].
    fn run(&self, buf: &mut [C], inverse: bool, col: &mut Vec<C>) {
        let (row, cf) = if inverse {
            (&self.row_i, &self.col_i)
        } else {
            (&self.row_f, &self.col_f)
        };
        row.process(buf);
        col.resize(self.nr, C::new(0.0, 0.0));
        for a in 0..self.na {
            for r in 0..self.nr {
                col[r] = buf[r * self.na + a];
            }
            cf.process(col);
            for r in 0..self.nr {
                buf[r * self.na + a] = col[r];
            }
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
    /// Inverse transform of which only rows 0..rows are needed: columns first, then those rows.
    fn inv_rows(&self, buf: &mut [C], rows: usize, col: &mut Vec<C>) {
        col.resize(self.nr, C::new(0.0, 0.0));
        for a in 0..self.na {
            for r in 0..self.nr {
                col[r] = buf[r * self.na + a];
            }
            self.col_i.process(col);
            for r in 0..self.nr {
                buf[r * self.na + a] = col[r];
            }
        }
        self.row_i.process(&mut buf[..rows * self.na]);
    }
}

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
    out: &Path,
    pool: &rayon::ThreadPool,
) -> Res<Vec<Candidate>> {
    if std::env::var("SFM_FFT_MODE").is_ok_and(|m| m == "cos") {
        run_cos(
            block, pts, grid, pos_step, radius, pitch, roll, ln_s, out, pool,
        )?;
        return Ok(Vec::new());
    }
    // SFM_FFT_DROP=f, SFM_FFT_ITERS=n: after each L2 pass, drop the fraction f of points with the
    // largest median weighted misfit over the first 40 basins, and search again.
    let t0 = Instant::now();
    let drop = env_f("SFM_FFT_DROP", 0.0);
    // SFM_FFT_DROPK=k instead drops the points scoring above k × the median score.
    let drop_k = env_f("SFM_FFT_DROPK", 0.0);
    let iters = env_f("SFM_FFT_ITERS", 1.0) as usize;
    // SFM_FFT_INFL=1: divide each point's weight by its pose-free height-σ inflation
    // √(1 + (along·u_z)²) (Block::inflation without the terrain gradient; u_z needs only gravity).
    let infl: std::collections::HashMap<[u64; 3], f64> = if env_f("SFM_FFT_INFL", 0.0) > 0.0 {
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
    } else {
        Default::default()
    };
    let inf = |p: &Vector3<f64>| {
        infl.get(&[p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
            .copied()
            .unwrap_or(1.0)
    };
    let mut cur: Vec<Vector3<f64>> = pts.to_vec();
    let tp = Instant::now();
    let pyr = pyramid(grid);
    if !pyr.is_empty() {
        eprintln!(
            "fft: pyramid {:?} in {:.2} s",
            pyr.iter()
                .map(|l| (l.0, l.1.step, l.1.n))
                .collect::<Vec<_>>(),
            tp.elapsed().as_secs_f64()
        );
    }
    // SFM_FFT_P1STEP=m: the passes that only score points use an m× coarser position lattice.
    let m1 = env_f("SFM_FFT_P1STEP", 1.0);
    // SFM_FFT_STEP=m: the final pass lattice step (default the grid search step).
    let pos_step = env_f("SFM_FFT_STEP", pos_step);
    let rejecting = drop > 0.0 || drop_k > 0.0;
    // SFM_FFT_P0STEP=m: the first pass alone uses an m× coarser lattice (default P1STEP).
    let m0 = env_f("SFM_FFT_P0STEP", m1);
    let step0 = if rejecting { pos_step * m0 } else { pos_step };
    let xy = std::env::var("SFM_FFT_MODE").is_ok_and(|m| m == "xy");
    let pass = |cur: &[Vector3<f64>], st: f64, only: Option<&[(f64, f64)]>| {
        if xy {
            run_xy(&inf, block, cur, grid, st, radius, pitch, roll, ln_s, pool)
        } else {
            run_l2(
                &inf, block, cur, grid, &pyr, st, radius, pitch, roll, ln_s, pool, only,
            )
        }
    };
    // SFM_FFT_PRUNE=k: a pass on a finer lattice than the one before scores only the lattice
    // points within k fine steps (per axis) of the previous pass's basins.
    let prune = env_f("SFM_FFT_PRUNE", 0.0) as i64;
    // SFM_FFT_PRUNE_EQ=1: prune a pass on the same lattice as the one before, too.
    let prune_eq = env_f("SFM_FFT_PRUNE_EQ", 0.0) > 0.0;
    // SFM_FFT_PRUNE_TOP=n: build the neighbourhood from only the n best basins (default all).
    let mut prune_top = env_f("SFM_FFT_PRUNE_TOP", f64::INFINITY) as usize;
    // SFM_FFT_PRUNE_FRAC=f: instead, n = f × the number of first-pass lattice positions, so the
    // cut grows with the search area.
    if let Ok(f) = std::env::var("SFM_FFT_PRUNE_FRAC") {
        let f: f64 = f.parse().unwrap_or(1.0);
        let r = (radius / step0).floor() as i64;
        let n0 = (-r..=r)
            .flat_map(|y| (-r..=r).map(move |x| (x, y)))
            .filter(|&(x, y)| (x as f64 * step0).hypot(y as f64 * step0) <= radius)
            .count();
        prune_top = (f * n0 as f64).ceil() as usize;
        eprintln!("fft: prune top {prune_top} basins ({f} × {n0} first-pass positions)");
    }
    let mut prev_step = step0;
    let mut basins = pass(&cur, step0, None)?;
    // SFM_FFT_DUMP_PASSES=1: write each pass's basins to fft-pK.tsv.
    let dump = |k: usize, b: &[Candidate]| -> Res<()> {
        if std::env::var("SFM_FFT_DUMP_PASSES").is_err() {
            return Ok(());
        }
        let mut s = String::from("rank\tcost\tyaw\tscale\teast\tnorth\tup\n");
        for (i, c) in b.iter().enumerate() {
            s += &format!("{i}\t{:.3}\t{:.2}\t{:.4}\t{:.0}\t{:.0}\t{:.1}\n", c.cost, c.yaw, c.scale, c.east, c.north, c.up);
        }
        fs::write(out.join(format!("fft-p{k}.tsv")), s)?;
        Ok(())
    };
    dump(0, &basins)?;
    // SFM_FFT_STEPS=m1,m2,...: lattice multipliers of the passes after the first (default: P1STEP
    // for each of ITERS passes but the last, which is 1). Points are rejected only before the
    // first ITERS of them.
    let sched: Vec<f64> = match std::env::var("SFM_FFT_STEPS") {
        Ok(s) => s.split(',').map(|x| x.trim().parse().unwrap_or(1.0)).collect(),
        Err(_) => (0..iters).map(|it| if it + 1 == iters { 1.0 } else { m1 }).collect(),
    };
    for (it, &m) in sched.iter().enumerate() {
        if !rejecting {
            break;
        }
        if it < iters {
        let sc = point_scores(&inf, block, &cur, grid, &basins, 40);
        let mut idx: Vec<usize> = (0..cur.len()).collect();
        idx.sort_by(|&a, &b| sc[a].total_cmp(&sc[b]));
        if drop_k > 0.0 {
            let thr = drop_k * sc[idx[idx.len() / 2]];
            idx.retain(|&i| sc[i] <= thr);
        } else {
            idx.truncate(((1.0 - drop) * cur.len() as f64).round() as usize);
        }
        cur = idx.into_iter().map(|i| cur[i]).collect();
        }
        let st = pos_step * m;
        let only: Option<Vec<(f64, f64)>> = (prune > 0 && (st < prev_step || prune_eq && st <= prev_step)).then(|| {
            let mut set = std::collections::BTreeSet::new();
            for b in basins.iter().take(prune_top) {
                let (bx, by) = ((b.east / st).round() as i64, (b.north / st).round() as i64);
                for dy in -prune..=prune {
                    for dx in -prune..=prune {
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
        basins = pass(&cur, st, only.as_deref())?;
        dump(it + 1, &basins)?;
        prev_step = st;
    }
    eprintln!(
        "fft: total L2 drop {drop} × {iters}: {} of {} pts in {:.2} s; {} basins",
        cur.len(),
        pts.len(),
        t0.elapsed().as_secs_f64(),
        basins.len()
    );
    let mut s = String::from("rank\tcost\tyaw\tscale\teast\tnorth\tup\n");
    for (i, c) in basins.iter().enumerate() {
        s += &format!(
            "{i}\t{:.3}\t{:.2}\t{:.4}\t{:.0}\t{:.0}\t{:.1}\n",
            c.cost, c.yaw, c.scale, c.east, c.north, c.up
        );
    }
    fs::write(out.join("fft.tsv"), s)?;
    dump_resid(block, &cur, grid, &basins, out)?;
    Ok(basins)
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
    pyr: &[(f64, Grid)],
    pos_step: f64,
    radius: f64,
    pitch: f64,
    roll: f64,
    ln_s: (f64, f64),
    pool: &rayon::ThreadPool,
    only: Option<&[(f64, f64)]>,
) -> Res<Vec<Candidate>> {
    let t0 = Instant::now();
    let na: usize = std::env::var("SFM_FFT_NA")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(256);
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
    eprintln!(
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
    let tilt = std::env::var("SFM_FFT_TILT").map_or(true, |v| v != "0");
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
    // SFM_FFT_PYR=c: sample row m from the blurriest pyramid level whose σ <= c × its cell width.
    let pc = env_f("SFM_FFT_PYR", 0.0);
    // SFM_FFT_MISS=v: height of samples off the DEM grid (a large v rules out every pose that
    // puts a point there, as the grid search does; 0 made off-grid corners fit like flat sea).
    let miss_h = env_f("SFM_FFT_MISS", 0.0);
    // SFM_FFT_CLAMP=1: sample off-grid points at the nearest grid edge instead.
    let clamp = env_f("SFM_FFT_CLAMP", 0.0) > 0.0;
    // SFM_FFT_WFEXP=a: cost × (mid scale / scale)^a (1 = as the grid search).
    let wf_exp = env_f("SFM_FFT_WFEXP", 1.0);
    let row_grid: Vec<&Grid> = rad
        .iter()
        .map(|&r| {
            pyr.iter()
                .rev()
                .find(|l| l.0 <= pc * r * dth)
                .map_or(grid, |l| &l.1)
        })
        .collect();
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

    let found: Vec<(Candidate, usize)> = pool.install(|| {
        pos.par_iter()
            .map_init(
                || {
                    let v = || vec![zero; nr * na];
                    (v(), v(), v(), v(), v(), v(), v(), v(), Vec::new())
                },
                |ws, &(e, n)| {
                    let tp0 = Instant::now();
                    let ws = &mut *ws;
                    let (d, t) = (&mut ws.0, &mut ws.1);
                    let (p1, p2, p3) = (&mut ws.2, &mut ws.3, &mut ws.4);
                    let (o1, o2, o3, scr) = (&mut ws.5, &mut ws.6, &mut ws.7, &mut ws.8);
                    let mut miss = 0usize;
                    d.fill(zero);
                    for m in 0..nr {
                        // Only the rows a point can reach.
                        if m >= nr_pts + ns {
                            break;
                        }
                        for (b, &(c, s)) in cs.iter().enumerate() {
                            let (x, y) = (e + rad[m] * c, n + rad[m] * s);
                            let (x, y) = if clamp {
                                let g = row_grid[m];
                                let lim = g.half - 1e-6 * g.half;
                                let hi = -g.half + (g.n - 1) as f64 * g.step - 1e-6 * g.half;
                                (x.clamp(-lim, hi), y.clamp(-lim, hi))
                            } else {
                                (x, y)
                            };
                            let h = match row_grid[m].at(x, y) {
                                Some(h) => h,
                                None => {
                                    miss += 1;
                                    miss_h
                                }
                            };
                            d[m * na + b] = C::new(h, h * h);
                        }
                    }
                    // d + i d2 in one transform; split with Hermitian symmetry. Products of real
                    // signals' spectra are packed in pairs (x + i y) so each inverse gives two outputs,
                    // and only the ns rows the scale loop reads are inverted along angle.
                    let tp1 = Instant::now();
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
                            if tilt {
                                p2[i] += iu * dd * fc[i];
                                p3[i] = dd * fs_[i];
                            }
                        }
                    }
                    f2.inv_rows_t(p1, ns, o1, scr);
                    f2.inv_rows_t(p2, ns, o2, scr);
                    if tilt {
                        f2.inv_rows_t(p3, ns, o3, scr);
                    }
                    let tp2 = Instant::now();
                    // Best (scale) per yaw bucket.
                    let mut best: Vec<Option<Candidate>> = vec![None; na.div_ceil(bucket)];
                    for kk in 0..ns {
                        let ls = ln_s.0 + kk as f64 * drho;
                        let s = ls.exp();
                        let wf = ((mid_ls - ls) * wf_exp).exp();
                        for j in 0..na {
                            let i = kk * na + j;
                            let (cad, cbd, cad2) =
                                (o1[i].re * norm, o1[i].im * norm, o2[i].re * norm);
                            let swd2 = s * s * swz2 - 2.0 * s * cbd + cad2;
                            let b0 = s * swz - cad;
                            let (c, h) = if tilt {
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
                            } else {
                                (swd2 - b0 * b0 / sw, b0 / sw)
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
                    let tp3 = Instant::now();
                    PROF[0].fetch_add(
                        (tp1 - tp0).as_nanos() as u64,
                        std::sync::atomic::Ordering::Relaxed,
                    );
                    PROF[1].fetch_add(
                        (tp2 - tp1).as_nanos() as u64,
                        std::sync::atomic::Ordering::Relaxed,
                    );
                    PROF[2].fetch_add(
                        (tp3 - tp2).as_nanos() as u64,
                        std::sync::atomic::Ordering::Relaxed,
                    );
                    (best.into_iter().flatten().collect::<Vec<_>>(), miss)
                },
            )
            .flat_map_iter(|(v, miss)| v.into_iter().map(move |c| (c, miss)))
            .collect()
    });
    let t_scan = t0.elapsed().as_secs_f64();
    eprintln!(
        "fftprof cpu s: dem {:.2} fft {:.2} scan {:.2}",
        PROF[0].swap(0, std::sync::atomic::Ordering::Relaxed) as f64 * 1e-9,
        PROF[1].swap(0, std::sync::atomic::Ordering::Relaxed) as f64 * 1e-9,
        PROF[2].swap(0, std::sync::atomic::Ordering::Relaxed) as f64 * 1e-9
    );
    let max_miss = found.iter().map(|f| f.1).max().unwrap_or(0);
    let mut cands: Vec<Candidate> = found.into_iter().map(|f| f.0).collect();
    cands.sort_by(|p, q| p.cost.total_cmp(&q.cost));
    let n_eval = pos.len() * ns * na;
    let t_sort = t0.elapsed().as_secs_f64();
    let basins = distinct(cands, 600.0, 12.0, 5000);
    eprintln!(
        "fftpass: scan {t_scan:.2} sort {t_sort:.2}; {} positions × {ns} scales × {na} yaws = {n_eval} poses ({} pts, image {nr}×{na}) in {:.2} s (prep {t_prep:.2} s); {} basins; max DEM misses/position {max_miss}",
        pos.len(),
        kept.len(),
        t0.elapsed().as_secs_f64(),
        basins.len()
    );
    Ok(basins)
}

/// SFM_FFT_REF="yaw,pitch,roll,scale,east,north,up": writes resid.tsv, one row per point: its
/// inverse-distance weight, then its misfit (minus the median misfit) at the reference pose and
/// at the first 40 basins.
fn dump_resid(
    block: &Block,
    pts: &[Vector3<f64>],
    grid: &Grid,
    basins: &[Candidate],
    out: &Path,
) -> Res<()> {
    let Ok(r) = std::env::var("SFM_FFT_REF") else {
        return Ok(());
    };
    let v: Vec<f64> = r.split(',').filter_map(|x| x.parse().ok()).collect();
    let mut poses = vec![[v[0], v[1], v[2], v[3].ln(), v[4], v[5], v[6]]];
    for c in basins.iter().take(40) {
        poses.push([c.yaw, c.pitch, c.roll, c.scale.ln(), c.east, c.north, c.up]);
    }
    let cols: Vec<Vec<f64>> = poses
        .iter()
        .map(|x| {
            let m = block.rotation(x);
            let mut r: Vec<f64> = pts
                .iter()
                .map(|p| {
                    let q = block.place(x, p, &m);
                    grid.at(q.x, q.y).map_or(f64::NAN, |h| q.z - h)
                })
                .collect();
            let mut s: Vec<f64> = r.iter().copied().filter(|x| x.is_finite()).collect();
            s.sort_by(f64::total_cmp);
            let med = s.get(s.len() / 2).copied().unwrap_or(0.0);
            r.iter_mut().for_each(|x| *x -= med);
            r
        })
        .collect();
    let mut s = String::from("w\tref");
    for i in 0..poses.len() - 1 {
        s += &format!("\tb{i}");
    }
    s.push('\n');
    for (i, p) in pts.iter().enumerate() {
        let w = block.median_dist / (p - block.path_centre).norm().max(1e-9);
        s += &format!("{w:.4}");
        for c in &cols {
            s += &format!("\t{:.1}", c[i]);
        }
        s.push('\n');
    }
    fs::write(out.join("resid.tsv"), s)?;
    Ok(())
}

fn env_f(k: &str, d: f64) -> f64 {
    std::env::var(k)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(d)
}

/// SFM_FFT_MODE=cos: robust score by phasor correlation (Fitch et al. 2002/2005). The kernel
/// is a Gaussian of width SFM_FFT_SIGMA (m) made periodic with period SFM_FFT_P (m), as a
/// cosine series Σ_k a_k cos(k ω r), ω = 2π/P; SFM_FFT_K harmonics (0 = until a_k < 0.02).
/// Per harmonic, each point is the phasor A e^{ikω s (z - zc)} and each DEM cell e^{-ikωD}, so
/// one complex correlation gives Σ A cos(kω(r + offset)) for every yaw and scale, and the
/// height offset is a 1D search per pose. Scale multiplies z inside the phase, so the scale
/// range is split into bands (phase error <= SFM_FFT_TOL rad at the band edges).
/// SFM_FFT_AMP=w weights points by inverse distance (as the grid), else 1. No tilt.
#[allow(clippy::too_many_arguments)]
fn run_cos(
    block: &Block,
    pts: &[Vector3<f64>],
    grid: &Grid,
    pos_step: f64,
    radius: f64,
    pitch: f64,
    roll: f64,
    ln_s: (f64, f64),
    out: &Path,
    pool: &rayon::ThreadPool,
) -> Res<()> {
    let t0 = Instant::now();
    let na = env_f("SFM_FFT_NA", 64.0) as usize;
    let dth = std::f64::consts::TAU / na as f64;
    let drho = dth;
    let period = env_f("SFM_FFT_P", 1000.0);
    let sigma = env_f("SFM_FFT_SIGMA", 100.0);
    let tol = env_f("SFM_FFT_TOL", 0.5);
    let w0 = std::f64::consts::TAU / period;
    let nk_env = env_f("SFM_FFT_K", 0.0) as usize;
    let mut coef = Vec::new();
    for k in 1.. {
        let a = (-0.5 * (k as f64 * w0 * sigma).powi(2)).exp();
        if (nk_env > 0 && k > nk_env) || (nk_env == 0 && a < 0.02) || k > 64 {
            break;
        }
        coef.push(a);
    }
    let nk = coef.len().max(1);
    if coef.is_empty() {
        coef.push(1.0);
    }
    let amp_w = std::env::var("SFM_FFT_AMP").is_ok_and(|v| v == "w");

    let x0 = [0.0, pitch, roll, 0.0, 0.0, 0.0, 0.0];
    let m0 = block.rotation(&x0);
    let q: Vec<Vector3<f64>> = pts.iter().map(|p| block.place(&x0, p, &m0)).collect();
    let x1 = [10.0, pitch, roll, 0.0, 0.0, 0.0, 0.0];
    let m1 = block.rotation(&x1);
    let (a, b) = (q[0], block.place(&x1, &pts[0], &m1));
    let dphi = ((b.y.atan2(b.x) - a.y.atan2(a.x)).to_degrees() + 540.0).rem_euclid(360.0) - 180.0;
    let yaw_per_rad = 10.0 / dphi.to_radians();

    let mut rs: Vec<f64> = q.iter().map(|p| p.xy().norm()).collect();
    rs.sort_by(f64::total_cmp);
    let r_lo = rs[rs.len() / 50].max(1e-9);
    let r_hi = *rs.last().unwrap();
    // (ln r, angle, amplitude, z)
    let mut kept: Vec<(f64, f64, f64, f64)> = Vec::new();
    for (p, v) in pts.iter().zip(&q) {
        let r = v.xy().norm();
        if r < r_lo {
            continue;
        }
        let amp = if amp_w {
            block.median_dist / (p - block.path_centre).norm().max(1e-9)
        } else {
            1.0
        };
        kept.push((r.ln(), v.y.atan2(v.x), amp, v.z));
    }
    let sw: f64 = kept.iter().map(|k| k.2).sum();
    let swz: f64 = kept.iter().map(|k| k.2 * k.3).sum();
    let zc = swz / sw;
    let zspread = kept
        .iter()
        .map(|k| (k.3 - zc).abs())
        .fold(0.0, f64::max)
        .max(1.0);
    let nr_pts = ((r_hi / r_lo).ln() / drho).ceil() as usize + 1;
    let ns = ((ln_s.1 - ln_s.0) / drho).ceil() as usize + 1;
    let nr = (nr_pts + ns).next_power_of_two();
    let s_max = ln_s.1.exp();
    let band_w = 2.0 * tol / (nk as f64 * w0 * s_max * zspread);
    let nb = (((ln_s.1 - ln_s.0) / band_w).ceil() as usize).clamp(1, ns);
    let band_of = |kk: usize| (kk * nb / ns).min(nb - 1);
    let f2 = Fft2::new(nr, na);
    let zero = C::new(0.0, 0.0);
    let mut col = Vec::new();
    let cell = |lr: f64, ang: f64| {
        let ir = ((lr - r_lo.ln()) / drho).round() as usize;
        let ia = ((ang / dth).round() as i64).rem_euclid(na as i64) as usize;
        ir * na + ia
    };
    // conj(FFT(conj(T))) so that IFFT(FFT(E) · spec) = Σ_x E[x + shift] T[x].
    let spec = |t: Vec<C>, col: &mut Vec<C>| -> Vec<C> {
        let mut t: Vec<C> = t.into_iter().map(|v| v.conj()).collect();
        f2.run(&mut t, false, col);
        t.into_iter().map(|v| v.conj()).collect()
    };
    let mut fa = vec![zero; nr * na];
    for &(lr, ang, amp, _) in &kept {
        fa[cell(lr, ang)].re += amp;
    }
    let fa = spec(fa, &mut col);
    // tspec[b * nk + k]
    let mut tspec = Vec::new();
    for bi in 0..nb {
        let kk_mid = (bi * ns + ns / 2) / nb;
        let lo = (0..ns).find(|&kk| band_of(kk) == bi).unwrap_or(kk_mid);
        let hi = (0..ns)
            .rev()
            .find(|&kk| band_of(kk) == bi)
            .unwrap_or(kk_mid);
        let sb = (ln_s.0 + 0.5 * (lo + hi) as f64 * drho).exp();
        for k in 1..=nk {
            let mut t = vec![zero; nr * na];
            for &(lr, ang, amp, z) in &kept {
                t[cell(lr, ang)] += C::from_polar(amp, k as f64 * w0 * sb * (z - zc));
            }
            tspec.push(spec(t, &mut col));
        }
    }
    let k_pos = (radius / pos_step).ceil() as i64;
    let mut pos = Vec::new();
    for iy in -k_pos..=k_pos {
        for ix in -k_pos..=k_pos {
            let (e, n) = (ix as f64 * pos_step, iy as f64 * pos_step);
            if e.hypot(n) <= radius {
                pos.push((e, n));
            }
        }
    }
    let rho0 = r_lo.ln() + ln_s.0;
    let rad: Vec<f64> = (0..nr).map(|m| (rho0 + m as f64 * drho).exp()).collect();
    let cs: Vec<(f64, f64)> = (0..na)
        .map(|b| ((b as f64 * dth).cos(), (b as f64 * dth).sin()))
        .collect();
    let norm = 1.0 / (nr * na) as f64;
    let bucket = (12.0f64.to_radians() / dth).round().max(1.0) as usize;
    let nh = 16 * nk;
    let ksum: f64 = coef.iter().sum();
    // SFM_FFT_TILTN tilts per axis over ±SFM_FFT_TILTMAX (1 = no tilt).
    let tn = env_f("SFM_FFT_TILTN", 1.0) as usize;
    let tmax = env_f("SFM_FFT_TILTMAX", MAX_TILT);
    let tv: Vec<f64> = if tn <= 1 {
        vec![0.0]
    } else {
        (0..tn)
            .map(|i| -tmax + 2.0 * tmax * i as f64 / (tn - 1) as f64)
            .collect()
    };
    let tilts: Vec<(f64, f64)> = tv
        .iter()
        .flat_map(|&a| tv.iter().map(move |&b| (a, b)))
        .collect();
    let t_prep = t0.elapsed().as_secs_f64();

    let found: Vec<Candidate> = pool.install(|| {
        pos.par_iter()
            .flat_map_iter(|&(e, n)| {
                let mut col = Vec::new();
                let mut d = vec![zero; nr * na];
                let mut valid = vec![false; nr * na];
                for m in 0..(nr_pts + ns).min(nr) {
                    for (b, &(c, s)) in cs.iter().enumerate() {
                        if let Some(h) = grid.at(e + rad[m] * c, n + rad[m] * s) {
                            d[m * na + b].re = h;
                            valid[m * na + b] = true;
                        }
                    }
                }
                let cam_floor = grid.at(e, n).map(|h| h + CLEARANCE);
                let d0 = d;
                let mut best: Vec<Option<Candidate>> = vec![None; na.div_ceil(bucket)];
                for &(p1, p2) in &tilts {
                    // Tilted terrain: the misfit's plane p1·north + p2·east moves to the DEM side.
                    let d: Vec<C> = if p1 == 0.0 && p2 == 0.0 {
                        d0.clone()
                    } else {
                        (0..nr * na)
                            .map(|i| {
                                let (m, b) = (i / na, i % na);
                                let (c, s) = cs[b];
                                let r = if m < nr_pts + ns { rad[m] } else { 0.0 };
                                C::new(d0[i].re + p1 * r * s + p2 * r * c, 0.0)
                            })
                            .collect()
                    };
                    // Σ A·D at each shift: the L2 offset centres the offset search.
                    let mut sad = d.clone();
                    f2.run(&mut sad, false, &mut col);
                    for (x, y) in sad.iter_mut().zip(&fa) {
                        *x *= y;
                    }
                    f2.run(&mut sad, true, &mut col);
                    // corr[b * nk + k]
                    let mut corr: Vec<Vec<C>> = vec![Vec::new(); nb * nk];
                    for k in 1..=nk {
                        let mut ek: Vec<C> = d
                            .iter()
                            .zip(&valid)
                            .map(|(h, &v)| {
                                if v {
                                    C::from_polar(1.0, -(k as f64) * w0 * h.re)
                                } else {
                                    zero
                                }
                            })
                            .collect();
                        f2.run(&mut ek, false, &mut col);
                        for bi in 0..nb {
                            let mut c: Vec<C> = ek
                                .iter()
                                .zip(&tspec[bi * nk + k - 1])
                                .map(|(x, y)| x * y)
                                .collect();
                            f2.run(&mut c, true, &mut col);
                            corr[bi * nk + k - 1] = c;
                        }
                    }
                    let mut ck = vec![zero; nk];
                    for kk in 0..ns {
                        let ls = ln_s.0 + kk as f64 * drho;
                        let s = ls.exp();
                        let bi = band_of(kk);
                        for j in 0..na {
                            let i = kk * na + j;
                            for k in 0..nk {
                                ck[k] = corr[bi * nk + k][i] * norm;
                            }
                            // residual r = s z - D - h = s (z - zc) - D - g, g = h - s zc.
                            let h_l2 = (s * swz - sad[i].re * norm) / sw;
                            let g_l2 = h_l2 - s * zc;
                            // camera height -h >= floor  =>  g <= -floor - s zc
                            let g_max = cam_floor.map_or(f64::INFINITY, |f| -f - s * zc);
                            let mut top = (f64::NEG_INFINITY, g_l2);
                            for t in 0..nh {
                                let g = g_l2 - 0.5 * period + period * t as f64 / nh as f64;
                                if g > g_max {
                                    continue;
                                }
                                let u = C::from_polar(1.0, -w0 * g);
                                let mut uk = u;
                                let mut sc = 0.0;
                                for k in 0..nk {
                                    sc += coef[k] * (ck[k] * uk).re;
                                    uk *= u;
                                }
                                if sc > top.0 {
                                    top = (sc, g);
                                }
                            }
                            if !top.0.is_finite() {
                                continue;
                            }
                            let h = top.1 + s * zc;
                            let cost = 1.0 - top.0 / (sw * ksum);
                            let yaw = j as f64 * dth * yaw_per_rad;
                            let cand = Candidate::new(&[yaw, pitch, roll, ls, e, n, -h], cost);
                            let slot = &mut best[j / bucket];
                            if slot.as_ref().is_none_or(|b| cost < b.cost) {
                                *slot = Some(cand);
                            }
                        }
                    }
                }
                best.into_iter().flatten()
            })
            .collect()
    });
    let mut cands = found;
    cands.sort_by(|p, q| p.cost.total_cmp(&q.cost));
    let basins = distinct(cands, 600.0, 12.0, 5000);
    eprintln!(
        "fft: cos P {period} σ {sigma} K {nk} bands {nb} (zspread {zspread:.0} m, s {:.2}-{:.2}); {} positions × {ns} scales × {na} yaws ({} pts, image {nr}×{na}) in {:.2} s (prep {t_prep:.2} s); {} basins",
        ln_s.0.exp(),
        s_max,
        pos.len(),
        kept.len(),
        t0.elapsed().as_secs_f64(),
        basins.len()
    );
    let mut s = String::from("rank\tcost\tyaw\tscale\teast\tnorth\tup\n");
    for (i, c) in basins.iter().enumerate() {
        s += &format!(
            "{i}\t{:.4}\t{:.2}\t{:.4}\t{:.0}\t{:.0}\t{:.1}\n",
            c.cost, c.yaw, c.scale, c.east, c.north, c.up
        );
    }
    fs::write(out.join("fft.tsv"), s)?;
    Ok(())
}

/// SFM_FFT_PYR > 0: coarser levels of the 300 m grid for far log-polar rings: (σ, grid) with σ
/// about 1 km on 250 m nodes and 3 km on 750 m nodes.
fn pyramid(grid: &Grid) -> Vec<(f64, Grid)> {
    if env_f("SFM_FFT_PYR", 0.0) <= 0.0 {
        return Vec::new();
    }
    let sub = |g: &Grid, k: usize| {
        let n = (g.n - 1) / k + 1;
        let z = g.dense();
        let mut v = Vec::with_capacity(n * n);
        for j in 0..n {
            for i in 0..n {
                v.push(z[j * k * g.n + i * k]);
            }
        }
        Grid::new(g.half, g.step * k as f64, n, v)
    };
    let mut out = Vec::new();
    let mut prev = (300.0f64, None::<Grid>);
    for (s, k) in [(1000.0f64, 5usize), (3000.0, 3)] {
        let src = prev.1.as_ref().unwrap_or(grid);
        let g = sub(&src.blurred((s * s - prev.0 * prev.0).sqrt()), k);
        out.push((s, sub(&g, 1)));
        prev = (s, Some(g));
    }
    out
}

/// SFM_FFT_MODE=xy: the FFT runs over camera position instead (translation in the map plane),
/// looping over yaw × scale. Per (yaw, scale) the points, rotated and scaled about the camera,
/// are splatted (bilinear) onto a raster of the lattice step, and five correlations with the
/// DEM raster (W, W·z, W·x, W·y against D; W against D²) give the same weighted L2 cost with
/// closed-form height and clamped tilts as `run_l2` at every lattice position at once.
#[allow(clippy::too_many_arguments)]
fn run_xy(
    inf: &dyn Fn(&Vector3<f64>) -> f64,
    block: &Block,
    pts: &[Vector3<f64>],
    grid: &Grid,
    step: f64,
    radius: f64,
    pitch: f64,
    roll: f64,
    ln_s: (f64, f64),
    pool: &rayon::ThreadPool,
) -> Res<Vec<Candidate>> {
    let t0 = Instant::now();
    let na = env_f("SFM_FFT_NA", 256.0) as usize;
    let dth = std::f64::consts::TAU / na as f64;
    let drho = dth;
    let ns = ((ln_s.1 - ln_s.0) / drho).ceil() as usize + 1;
    let x0 = [0.0, pitch, roll, 0.0, 0.0, 0.0, 0.0];
    let m0 = block.rotation(&x0);
    let x1 = [10.0, pitch, roll, 0.0, 0.0, 0.0, 0.0];
    let m1 = block.rotation(&x1);
    let (a, b) = (
        block.place(&x0, &pts[0], &m0),
        block.place(&x1, &pts[0], &m1),
    );
    let dphi = ((b.y.atan2(b.x) - a.y.atan2(a.x)).to_degrees() + 540.0).rem_euclid(360.0) - 180.0;
    let yaw_per_rad = 10.0 / dphi.to_radians();
    // (x, y, z at scale 1, W)
    let kept: Vec<(f64, f64, f64, f64)> = pts
        .iter()
        .map(|p| {
            let v = block.place(&x0, p, &m0);
            let w = block.median_dist / (p - block.path_centre).norm().max(1e-9) / inf(p);
            (v.x, v.y, v.z, w * w)
        })
        .collect();
    let r_hi = kept.iter().map(|k| k.0.hypot(k.1)).fold(0.0, f64::max);
    let s_max = ln_s.1.exp();
    let kc = (radius / step).ceil() as i64;
    let ku = (r_hi * s_max / step).ceil() as i64 + 1;
    let kk_all = kc + ku;
    let n = ((2 * kk_all + 1) as usize).next_power_of_two();
    let f2 = Fft2::new(n, n);
    let zero = C::new(0.0, 0.0);
    let wrap = |i: i64| i.rem_euclid(n as i64) as usize;
    // DEM raster D + i D² (off-grid samples at the nearest edge), transformed once, split.
    let lim = grid.half - 1e-6 * grid.half;
    let hi = -grid.half + (grid.n - 1) as f64 * grid.step - 1e-6 * grid.half;
    let mut d = vec![zero; n * n];
    for iy in -kk_all..=kk_all {
        for ix in -kk_all..=kk_all {
            let (x, y) = (
                (ix as f64 * step).clamp(-lim, hi),
                (iy as f64 * step).clamp(-lim, hi),
            );
            let h = grid.at(x, y).unwrap_or(0.0);
            d[wrap(iy) * n + wrap(ix)] = C::new(h, h * h);
        }
    }
    let mut dt = vec![zero; n * n];
    let mut scr = Vec::new();
    f2.fwd_t(&mut d, &mut dt, &mut scr);
    let mut dd = vec![zero; n * n];
    let mut dd2 = vec![zero; n * n];
    for i in 0..n * n {
        let (bx, m) = (i / n, i % n);
        let ii = ((n - bx) % n) * n + (n - m) % n;
        let (z, zc) = (dt[i], dt[ii].conj());
        dd[i] = (z + zc) * 0.5;
        dd2[i] = (z - zc) * C::new(0.0, -0.5);
    }
    drop(dt);
    drop(d);
    let t_prep = t0.elapsed().as_secs_f64();

    // Output positions (lattice offsets within the radius).
    let mut pos: Vec<(i64, i64)> = Vec::new();
    for iy in -kc..=kc {
        for ix in -kc..=kc {
            if (ix as f64 * step).hypot(iy as f64 * step) <= radius {
                pos.push((ix, iy));
            }
        }
    }
    let bucket = (12.0f64.to_radians() / dth).round().max(1.0) as usize;
    let nb = na.div_ceil(bucket);
    let mid_ls = 0.5 * (block.ln_scale.0 + block.ln_scale.1);
    let wf_exp = env_f("SFM_FFT_WFEXP", 1.0);
    let norm = 1.0 / (n * n) as f64;
    // Best per (position, yaw bucket): (rms, ln scale, yaw bin, up).
    type Best = Vec<(f64, f64, u32, f64)>;
    let empty = || -> Best { vec![(f64::INFINITY, 0.0, 0, 0.0); pos.len() * nb] };
    let combos: Vec<(usize, usize)> = (0..ns)
        .flat_map(|kk| (0..na).map(move |j| (kk, j)))
        .collect();
    let best: Best = pool.install(|| {
        combos
            .par_iter()
            .fold(
                || {
                    let v = || vec![zero; n * n];
                    (empty(), v(), v(), v(), v(), v(), v(), v(), v(), Vec::new())
                },
                |mut acc, &(kk, j)| {
                    let ls = ln_s.0 + kk as f64 * drho;
                    let s = ls.exp();
                    let (st, ct) = (j as f64 * dth).sin_cos();
                    let (pa, pb) = (&mut acc.1, &mut acc.2);
                    pa.fill(zero);
                    pb.fill(zero);
                    // Sums for the plane fit, from the exact offsets.
                    let (mut sw, mut swz, mut swz2) = (0.0, 0.0, 0.0);
                    let (mut sx, mut sy, mut sxx, mut sxy, mut syy, mut sxz, mut syz) =
                        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
                    for &(x, y, z, w) in &kept {
                        let (ux, uy) = (s * (ct * x - st * y), s * (st * x + ct * y));
                        sw += w;
                        swz += w * z;
                        swz2 += w * z * z;
                        sx += w * ux;
                        sy += w * uy;
                        sxx += w * ux * ux;
                        sxy += w * ux * uy;
                        syy += w * uy * uy;
                        sxz += w * ux * z;
                        syz += w * uy * z;
                        let (fx, fy) = (ux / step, uy / step);
                        let (ix, iy) = (fx.floor(), fy.floor());
                        let (ax, ay) = (fx - ix, fy - iy);
                        for (ox, oy, bw) in [
                            (0, 0, (1.0 - ax) * (1.0 - ay)),
                            (1, 0, ax * (1.0 - ay)),
                            (0, 1, (1.0 - ax) * ay),
                            (1, 1, ax * ay),
                        ] {
                            let c = wrap(iy as i64 + oy) * n + wrap(ix as i64 + ox);
                            let ww = w * bw;
                            pa[c] += C::new(ww, ww * z);
                            pb[c] += C::new(ww * ux, ww * uy);
                        }
                    }
                    let (ta, tb, scr) = (&mut acc.3, &mut acc.4, &mut acc.9);
                    f2.fwd_t(pa, ta, scr);
                    f2.fwd_t(pb, tb, scr);
                    let (q1, q2, q3) = (&mut acc.5, &mut acc.6, &mut acc.7);
                    let iu = C::new(0.0, 1.0);
                    for i in 0..n * n {
                        let (bx, m) = (i / n, i % n);
                        let ii = ((n - bx) % n) * n + (n - m) % n;
                        let (za, zac) = (ta[i], ta[ii].conj());
                        let (zb, zbc) = (tb[i], tb[ii].conj());
                        let w_ = (za + zac) * 0.5;
                        let wz = (za - zac) * C::new(0.0, -0.5);
                        let wx = (zb + zbc) * 0.5;
                        let wy = (zb - zbc) * C::new(0.0, -0.5);
                        q1[i] = w_.conj() * dd[i] + iu * (w_.conj() * dd2[i]);
                        q2[i] = wz.conj() * dd[i] + iu * (wx.conj() * dd[i]);
                        q3[i] = wy.conj() * dd[i];
                    }
                    let (o1, o2) = (&mut acc.3, &mut acc.4);
                    f2.inv_rows_t(q1, n, o1, scr);
                    f2.inv_rows_t(q2, n, o2, scr);
                    let o3 = &mut acc.8;
                    f2.inv_rows_t(q3, n, o3, scr);
                    let am = Matrix3::new(sw, sx, sy, sx, sxx, sxy, sy, sxy, syy);
                    let ainv = am.try_inverse();
                    let wf = ((mid_ls - ls) * wf_exp).exp();
                    let bslot = j / bucket;
                    for (pi, &(ix, iy)) in pos.iter().enumerate() {
                        let c = wrap(iy) * n + wrap(ix);
                        let (cad, cad2) = (o1[c].re * norm, o1[c].im * norm);
                        let (cbd, ccx, ccy) = (o2[c].re * norm, o2[c].im * norm, o3[c].re * norm);
                        // y = D - s z; minimise Σ W (y - h - p1 ux - p2 uy)².
                        let swy2 = cad2 - 2.0 * s * cbd + s * s * swz2;
                        let bv = Vector3::new(cad - s * swz, ccx - s * sxz, ccy - s * syz);
                        let p = ainv.map_or(Vector3::new(bv[0] / sw, 0.0, 0.0), |m| m * bv);
                        let (p1, p2) = (
                            p[1].clamp(-MAX_TILT, MAX_TILT),
                            p[2].clamp(-MAX_TILT, MAX_TILT),
                        );
                        let p = Vector3::new((bv[0] - sx * p1 - sy * p2) / sw, p1, p2);
                        let cst = swy2 - 2.0 * p.dot(&bv) + p.dot(&(am * p));
                        let rms = (cst.max(0.0) / sw).sqrt() * wf;
                        let slot = &mut acc.0[pi * nb + bslot];
                        if rms < slot.0 {
                            *slot = (rms, ls, j as u32, p[0]);
                        }
                    }
                    acc
                },
            )
            .map(|acc| acc.0)
            .reduce(empty, |mut a, b| {
                for (x, y) in a.iter_mut().zip(b) {
                    if y.0 < x.0 {
                        *x = y;
                    }
                }
                a
            })
    });
    let mut cands: Vec<Candidate> = best
        .iter()
        .enumerate()
        .filter(|(_, b)| b.0.is_finite())
        .map(|(i, b)| {
            let (ix, iy) = pos[i / nb];
            let yaw = b.2 as f64 * dth * yaw_per_rad;
            Candidate::new(
                &[
                    yaw,
                    pitch,
                    roll,
                    b.1,
                    ix as f64 * step,
                    iy as f64 * step,
                    b.3,
                ],
                b.0,
            )
        })
        .collect();
    cands.sort_by(|p, q| p.cost.total_cmp(&q.cost));
    let basins = distinct(cands, 600.0, 12.0, 5000);
    eprintln!(
        "fftxy: {} positions × {ns} scales × {na} yaws ({} pts, raster {n}², step {step} m) in {:.2} s (prep {t_prep:.2} s); {} basins",
        pos.len(),
        kept.len(),
        t0.elapsed().as_secs_f64(),
        basins.len()
    );
    Ok(basins)
}
