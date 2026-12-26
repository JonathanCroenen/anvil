//! Linear relations between joint rates, the stops that bound them, and the impulses that enforce
//! both.

use rapier3d::na::{DMatrix, DVector};

/// A linear relation between coordinate rates.
#[derive(Clone)]
pub(super) struct Row {
    pub coefficients: Vec<(usize, f64)>,
    pub rhs: f64,
    /// Largest impulse the row may apply; unbounded for couplings.
    pub max_impulse: f64,
}

/// A stop: the rate of a coordinate may not go beyond `bound`, against which the stop can push but
/// not pull.
pub(super) struct Stop {
    pub coordinate: usize,
    pub side: Side,
    pub bound: f64,
}

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Side {
    Low,
    High,
}

impl Stop {
    /// How far a rate is beyond the stop; negative on the free side.
    fn excess(&self, rate: f64) -> f64 {
        match self.side {
            Side::Low => self.bound - rate,
            Side::High => rate - self.bound,
        }
    }

    /// Whether an impulse on the coordinate would hold it at the stop rather than push it away.
    fn is_pull(&self, impulse: f64) -> bool {
        match self.side {
            Side::Low => impulse < 0.0,
            Side::High => impulse > 0.0,
        }
    }
}

pub(super) struct Solution {
    /// Change of every coordinate rate.
    pub change: DVector<f64>,
    /// Impulse applied by every row.
    pub impulses: Vec<f64>,
}

/// Finds the change of `rates` that satisfies every row without going beyond any stop. Bounded rows
/// give in at their largest impulse, so that a motor stalls when its load reaches a stop. The
/// impulses reported are those of the rows.
pub(super) fn solve(
    mass_inverse: &DMatrix<f64>,
    rates: &DVector<f64>,
    rows: &[Row],
    stops: &[Stop],
) -> Solution {
    /// Rates (rad/s, m/s) or positions (rad, m) this far beyond a stop count as being at it.
    const TOLERANCE: f64 = 1.0e-7;

    let mut extended = rows.to_vec();
    // Stops the mechanism rests against, in the order of their rows.
    let mut touched: Vec<usize> = Vec::new();
    // Every round adds or releases one stop. Only stops that contradict each other could take
    // turns forever.
    let mut rounds = 0..4 * stops.len();
    loop {
        let mut solution = solve_rows(mass_inverse, rates, &extended);
        let can_continue = rounds.next().is_some();
        let pulling = (0..touched.len())
            .find(|&i| stops[touched[i]].is_pull(solution.impulses[rows.len() + i]));
        if let Some(i) = pulling.filter(|_| can_continue) {
            touched.remove(i);
            extended.remove(rows.len() + i);
            continue;
        }
        let excess = |s: usize| {
            let d = stops[s].coordinate;
            stops[s].excess(rates[d] + solution.change[d])
        };
        // Weighing by the square root of the inertia makes hinges and sliders comparable.
        let severity = |s: usize| {
            let d = stops[s].coordinate;
            excess(s) / mass_inverse[(d, d)].sqrt()
        };
        let worst = (0..stops.len())
            .filter(|&s| !touched.contains(&s) && excess(s) > TOLERANCE)
            .max_by(|&a, &b| severity(a).total_cmp(&severity(b)));
        if let Some(worst) = worst.filter(|_| can_continue) {
            touched.push(worst);
            extended.push(Row {
                coefficients: vec![(stops[worst].coordinate, 1.0)],
                rhs: stops[worst].bound,
                max_impulse: f64::INFINITY,
            });
            continue;
        }
        solution.impulses.truncate(rows.len());
        return solution;
    }
}

/// Finds the change of `rates` that satisfies every row, with bounded rows giving in at their
/// largest impulse.
fn solve_rows(mass_inverse: &DMatrix<f64>, rates: &DVector<f64>, rows: &[Row]) -> Solution {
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

#[cfg(test)]
mod tests {
    use super::*;

    fn stops(coordinate: usize, low: f64, high: f64) -> [Stop; 2] {
        [(Side::Low, low), (Side::High, high)].map(|(side, bound)| Stop {
            coordinate,
            side,
            bound,
        })
    }

    /// Final rates and row impulses of two coordinates of unit inertia, the second geared to the
    /// first at a ratio of 2, whose motor aims for a rate of 3.
    fn geared(max_impulse: f64, stops: &[Stop]) -> (DVector<f64>, Vec<f64>) {
        let gear = Row {
            coefficients: vec![(1, 1.0), (0, -2.0)],
            rhs: 0.0,
            max_impulse: f64::INFINITY,
        };
        let motor = Row {
            coefficients: vec![(0, 1.0)],
            rhs: 3.0,
            max_impulse,
        };
        let rates = DVector::zeros(2);
        let solution = solve(&DMatrix::identity(2, 2), &rates, &[gear, motor], stops);
        (rates + solution.change, solution.impulses)
    }

    #[test]
    fn motor_stalls_when_its_load_reaches_a_stop() {
        let (rates, impulses) = geared(100.0, &stops(1, -1.0, 1.0));
        assert!((rates[1] - 1.0).abs() < 1e-6 && (rates[0] - 0.5).abs() < 1e-6);
        assert_eq!(impulses.len(), 2);
        assert!((impulses[1] - 100.0).abs() < 1e-6, "{impulses:?}");
    }

    #[test]
    fn stops_do_not_act_on_rates_within_their_bounds() {
        let (rates, _) = geared(100.0, &stops(1, -10.0, 10.0));
        assert!((rates[0] - 3.0).abs() < 1e-6 && (rates[1] - 6.0).abs() < 1e-6);
        // This motor is too weak to get its load to the stop: 1 / (1 + 2 * 2) per unit of impulse.
        let (rates, _) = geared(2.0, &stops(1, -1.0, 1.0));
        assert!((rates[0] - 0.4).abs() < 1e-6 && (rates[1] - 0.8).abs() < 1e-6);
    }

    #[test]
    fn stop_lets_go_when_another_one_holds_the_load_first() {
        // The first stop is hit hardest, yet the second leaves the coordinate short of it.
        let both: Vec<Stop> = stops(0, -1.0, 1.0)
            .into_iter()
            .chain(stops(1, -1.0, 1.0))
            .collect();
        let (rates, _) = geared(100.0, &both);
        assert!((rates[1] - 1.0).abs() < 1e-6 && (rates[0] - 0.5).abs() < 1e-6);
    }
}
