//! Linear relations between joint rates and the impulses that enforce them.

use rapier3d::na::{DMatrix, DVector};

/// A linear relation between coordinate rates.
pub(super) struct Row {
    pub coefficients: Vec<(usize, f64)>,
    pub rhs: f64,
    /// Largest impulse the row may apply; unbounded for couplings.
    pub max_impulse: f64,
}

pub(super) struct Solution {
    /// Change of every coordinate rate.
    pub change: DVector<f64>,
    /// Impulse applied by every row.
    pub impulses: Vec<f64>,
}

/// Finds the change of `rates` that satisfies every row, with bounded rows giving in at their
/// largest impulse.
pub(super) fn solve_rows(
    mass_inverse: &DMatrix<f64>,
    rates: &DVector<f64>,
    rows: &[Row],
) -> Solution {
    let mut change = DVector::zeros(rates.len());
    let mut applied = vec![0.0; rows.len()];
    let jacobian = jacobian(rows.iter().map(|row| &row.coefficients[..]), rates.len());
    let response = mass_inverse * jacobian.transpose();
    let mut active: Vec<usize> = (0..rows.len()).collect();
    while !active.is_empty() {
        let current = rates + &change;
        let k = active.len();
        let system = DMatrix::from_fn(k, k, |i, j| {
            jacobian
                .row(active[i])
                .transpose()
                .dot(&response.column(active[j]))
        });
        let error = DVector::from_fn(k, |i, _| {
            rows[active[i]].rhs - jacobian.row(active[i]).transpose().dot(&current)
        });
        let impulses = regularized_inverse(&system) * error;
        let overload = |i: usize| impulses[i].abs() / rows[active[i]].max_impulse;
        let worst = (0..k)
            .filter(|&i| overload(i) > 1.0)
            .max_by(|&a, &b| overload(a).total_cmp(&overload(b)));
        match worst {
            Some(i) => {
                let row = active.remove(i);
                let limit = rows[row].max_impulse.copysign(impulses[i]);
                applied[row] = limit;
                change += response.column(row) * limit;
            }
            None => {
                for (i, &row) in active.iter().enumerate() {
                    applied[row] = impulses[i];
                    change += response.column(row) * impulses[i];
                }
                break;
            }
        }
    }
    Solution {
        change,
        impulses: applied,
    }
}

/// Matrix with one linear relation per row over `count` coordinates.
pub(super) fn jacobian<'a>(
    rows: impl ExactSizeIterator<Item = &'a [(usize, f64)]>,
    count: usize,
) -> DMatrix<f64> {
    let mut jacobian = DMatrix::zeros(rows.len(), count);
    for (i, row) in rows.enumerate() {
        for &(d, c) in row {
            jacobian[(i, d)] += c;
        }
    }
    jacobian
}

/// Inverse of a symmetric positive semi-definite matrix, with its rows scaled to unit diagonal and
/// slightly regularized so that redundant relations (several planets in one stage) stay solvable.
pub(super) fn regularized_inverse(matrix: &DMatrix<f64>) -> DMatrix<f64> {
    const REGULARIZATION: f64 = 1.0e-9;
    let n = matrix.nrows();
    let scale: Vec<f64> = (0..n)
        .map(|i| {
            let d = matrix[(i, i)];
            if d > 0.0 { 1.0 / d.sqrt() } else { 0.0 }
        })
        .collect();
    let scaled = DMatrix::from_fn(n, n, |i, j| {
        let regularization = if i == j { REGULARIZATION } else { 0.0 };
        let empty_row = if i == j && scale[i] == 0.0 { 1.0 } else { 0.0 };
        matrix[(i, j)] * scale[i] * scale[j] + regularization + empty_row
    });
    match scaled.cholesky() {
        Some(factor) => {
            let inverse = factor.inverse();
            DMatrix::from_fn(n, n, |i, j| inverse[(i, j)] * scale[i] * scale[j])
        }
        None => DMatrix::zeros(n, n),
    }
}
