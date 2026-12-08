//! Small dense Levenberg–Marquardt with a numeric (central-difference) Jacobian.
//! Our problems have ≤ 7 parameters and ≤ a few hundred residuals.

use nalgebra::{DMatrix, DVector};

#[derive(Debug, Clone, Copy)]
pub struct LmOptions {
    pub max_iters: usize,
    /// Stop when the relative cost decrease falls below this.
    pub rel_tol: f64,
    pub lambda0: f64,
    /// Forward instead of central differences: half the residual evaluations per Jacobian,
    /// for residuals that are smooth at the step scale.
    pub forward: bool,
    /// Return the Jacobian at the solution (`LmOutcome::jacobian`). Without it, no
    /// Jacobian is computed that no step uses.
    pub jacobian: bool,
}

impl Default for LmOptions {
    fn default() -> Self {
        Self {
            max_iters: 50,
            rel_tol: 1e-10,
            lambda0: 1e-3,
            forward: false,
            jacobian: true,
        }
    }
}

pub struct LmOutcome {
    pub x: DVector<f64>,
    /// ½‖r‖² at `x`.
    pub cost: f64,
    pub iterations: usize,
    pub converged: bool,
    /// Jacobian at `x`, if `LmOptions::jacobian`.
    pub jacobian: Option<DMatrix<f64>>,
}

fn cost(r: &DVector<f64>) -> f64 {
    0.5 * r.norm_squared()
}

pub fn jacobian(
    f: &impl Fn(&DVector<f64>) -> DVector<f64>,
    x: &DVector<f64>,
    m: usize,
    steps: &[f64],
) -> DMatrix<f64> {
    let mut j = DMatrix::zeros(m, x.len());
    for k in 0..x.len() {
        let mut xp = x.clone();
        xp[k] += steps[k];
        let mut xm = x.clone();
        xm[k] -= steps[k];
        j.set_column(k, &((f(&xp) - f(&xm)) / (2.0 * steps[k])));
    }
    j
}

/// Forward-difference Jacobian at `x`, where `f(x)` is `r`.
pub fn forward_jacobian(
    f: &impl Fn(&DVector<f64>) -> DVector<f64>,
    x: &DVector<f64>,
    r: &DVector<f64>,
    steps: &[f64],
) -> DMatrix<f64> {
    let mut j = DMatrix::zeros(r.len(), x.len());
    for k in 0..x.len() {
        let mut xp = x.clone();
        xp[k] += steps[k];
        j.set_column(k, &((f(&xp) - r) / steps[k]));
    }
    j
}

/// Minimises ½‖f(x)‖². `steps` are the finite-difference steps per parameter.
pub fn minimize(
    f: impl Fn(&DVector<f64>) -> DVector<f64>,
    x0: DVector<f64>,
    steps: &[f64],
    opts: &LmOptions,
) -> LmOutcome {
    minimize_bounded(f, |_: &DVector<f64>| f64::NEG_INFINITY, x0, steps, opts)
}

/// [`minimize`] given a cheap lower bound of ½‖f(x)‖²: a trial step whose bound already
/// reaches the current cost would be rejected, so `f` is not evaluated there. The steps
/// taken, and so the outcome, are those of [`minimize`].
pub fn minimize_bounded(
    f: impl Fn(&DVector<f64>) -> DVector<f64>,
    bound: impl Fn(&DVector<f64>) -> f64,
    x0: DVector<f64>,
    steps: &[f64],
    opts: &LmOptions,
) -> LmOutcome {
    let jac = |x: &DVector<f64>, r: &DVector<f64>| {
        if opts.forward {
            forward_jacobian(&f, x, r, steps)
        } else {
            jacobian(&f, x, r.len(), steps)
        }
    };
    minimize_with(&f, bound, jac, x0, opts)
}

/// Minimises ½‖f(x)‖² with the Jacobian from `jac` (`f` and its derivative at `x`).
pub fn minimize_analytic(
    f: impl Fn(&DVector<f64>) -> DVector<f64>,
    jac: impl Fn(&DVector<f64>) -> DMatrix<f64>,
    x0: DVector<f64>,
    opts: &LmOptions,
) -> LmOutcome {
    let jac = |x: &DVector<f64>, _: &DVector<f64>| jac(x);
    minimize_with(&f, |_: &DVector<f64>| f64::NEG_INFINITY, jac, x0, opts)
}

fn minimize_with(
    f: &impl Fn(&DVector<f64>) -> DVector<f64>,
    bound: impl Fn(&DVector<f64>) -> f64,
    jac: impl Fn(&DVector<f64>, &DVector<f64>) -> DMatrix<f64>,
    x0: DVector<f64>,
    opts: &LmOptions,
) -> LmOutcome {
    let mut x = x0;
    let mut r = f(&x);
    let mut c = cost(&r);
    let mut lambda = opts.lambda0;
    let mut converged = false;
    let mut iterations = 0;
    let mut j = jac(&x, &r);
    // Whether `j` is the Jacobian at `x`: only a step that also ends the loop leaves it stale.
    let mut fresh = true;
    while iterations < opts.max_iters {
        iterations += 1;
        let jtj = j.transpose() * &j;
        let g = j.transpose() * &r;
        let mut improved = false;
        for _ in 0..12 {
            let mut a = jtj.clone();
            for i in 0..a.nrows() {
                a[(i, i)] += lambda * jtj[(i, i)].max(1e-12);
            }
            let Some(delta) = a.cholesky().map(|ch| ch.solve(&-&g)) else {
                lambda *= 10.0;
                continue;
            };
            let xn = &x + &delta;
            if bound(&xn) >= c {
                lambda *= 4.0;
                continue;
            }
            let rn = f(&xn);
            let cn = cost(&rn);
            if cn < c {
                let rel = (c - cn) / c.max(1e-300);
                (x, r) = (xn, rn);
                c = cn;
                lambda = (lambda / 3.0).max(1e-12);
                improved = true;
                fresh = false;
                converged = rel < opts.rel_tol;
                break;
            }
            lambda *= 4.0;
        }
        if !improved {
            // No step reduces the cost: we are at a (local) minimum.
            converged = true;
        }
        if converged || (iterations == opts.max_iters && !opts.jacobian) {
            break;
        }
        j = jac(&x, &r);
        fresh = true;
    }
    let jacobian = match (opts.jacobian, fresh) {
        (false, _) => None,
        (true, true) => Some(j),
        (true, false) => Some(jac(&x, &r)),
    };
    LmOutcome {
        x,
        cost: c,
        iterations,
        converged,
        jacobian,
    }
}

/// Huber-robustified residual: returns r' with r'²/2 equal to the Huber loss of r.
pub fn huber(r: f64, k: f64) -> f64 {
    let a = r.abs();
    if a <= k {
        r
    } else {
        r.signum() * (2.0 * k * a - k * k).sqrt()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn rosenbrock() {
        let f = |x: &DVector<f64>| DVector::from_vec(vec![10.0 * (x[1] - x[0] * x[0]), 1.0 - x[0]]);
        let out = minimize(
            f,
            DVector::from_vec(vec![-1.2, 1.0]),
            &[1e-7, 1e-7],
            &LmOptions {
                max_iters: 200,
                ..Default::default()
            },
        );
        assert!(out.converged);
        assert_abs_diff_eq!(out.x[0], 1.0, epsilon = 1e-6);
        assert_abs_diff_eq!(out.x[1], 1.0, epsilon = 1e-6);
    }

    #[test]
    fn huber_is_quadratic_then_linear() {
        assert_eq!(huber(0.5, 1.0), 0.5);
        assert_abs_diff_eq!(
            huber(3.0, 1.0).powi(2) / 2.0,
            1.0 * (3.0 - 0.5),
            epsilon = 1e-12
        );
        assert!(huber(-3.0, 1.0) < 0.0);
    }
}
