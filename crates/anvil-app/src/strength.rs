//! How safety factors of the stress analysis are judged and written.

/// Lowest safety factor that leaves a comfortable margin.
const COMFORTABLE: f32 = 1.5;
/// Factors from here on only say that the part is hardly loaded.
const HARDLY_LOADED: f32 = 100.0;

/// Judgement of a safety factor, the strength of a part divided by the stress in it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Safety {
    Safe,
    /// Holds, but with little margin.
    Marginal,
    Failing,
}

impl Safety {
    pub fn of(factor: f32) -> Self {
        if factor >= COMFORTABLE {
            Self::Safe
        } else if factor >= 1.0 {
            Self::Marginal
        } else {
            Self::Failing
        }
    }
}

pub fn format_safety_factor(factor: f32) -> String {
    if factor >= HARDLY_LOADED {
        format!("over {HARDLY_LOADED:.0}")
    } else {
        format!("{factor:.2}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn safety_factors_are_judged_by_their_margin() {
        for (factor, safety) in [
            (999.0, Safety::Safe),
            (1.5, Safety::Safe),
            (1.499, Safety::Marginal),
            (1.0, Safety::Marginal),
            (0.999, Safety::Failing),
            (0.0, Safety::Failing),
            (f32::NAN, Safety::Failing),
        ] {
            assert_eq!(Safety::of(factor), safety, "{factor}");
        }
    }

    #[test]
    fn huge_safety_factors_are_not_spelled_out() {
        assert_eq!(format_safety_factor(1.234), "1.23");
        assert_eq!(format_safety_factor(99.9), "99.90");
        assert_eq!(format_safety_factor(999.0), "over 100");
    }
}
