//! How safety factors of the stress analysis are judged and written.

use anvil_core::{StressConfidence, StressReport};

/// Lowest safety factor that leaves a comfortable margin by default.
const COMFORTABLE: f32 = 1.5;
/// Factors from here on only say that the part is hardly loaded.
const HARDLY_LOADED: f32 = 100.0;

/// Judgement of a safety factor, the strength of a part divided by the stress in it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Safety {
    Safe,
    /// Holds, but with little margin.
    Marginal,
    /// Numerically above target, but beam-theory reliability caveats apply.
    Unreliable,
    Failing,
}

impl Safety {
    pub fn of_with(factor: f32, target: f32, confidence: StressConfidence) -> Self {
        if !factor.is_finite() || factor < 1.0 {
            return Self::Failing;
        }
        let target = if target.is_finite() && target > 0.0 {
            target
        } else {
            COMFORTABLE
        };
        if factor < target {
            Self::Marginal
        } else if confidence == StressConfidence::Low {
            Self::Unreliable
        } else {
            Self::Safe
        }
    }

    pub fn of_factor(factor: f32, report: &StressReport) -> Self {
        Self::of_with(
            factor,
            report.min_safety_factor.unwrap_or(COMFORTABLE),
            report.confidence,
        )
    }

    pub fn of_report(report: &StressReport) -> Self {
        let factors = [
            Some(report.safety_factor),
            Some(report.layer_safety_factor),
            report.buckling_safety_factor,
        ];
        let mut weakest = f32::INFINITY;
        for factor in factors.into_iter().flatten() {
            if !factor.is_finite() {
                return Self::Failing;
            }
            weakest = weakest.min(factor);
        }
        Self::of_factor(weakest, report)
    }

    pub fn badge(self) -> &'static str {
        match self {
            Self::Safe => "SAFE",
            Self::Marginal => "MARGINAL",
            Self::Unreliable => "UNRELIABLE",
            Self::Failing => "FAILS",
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

    fn sample_report() -> StressReport {
        StressReport {
            part: "beam".into(),
            material: "PLA".into(),
            infill: 1.0,
            method: anvil_core::STRESS_METHOD.into(),
            confidence: StressConfidence::Approximate,
            assumptions: Vec::new(),
            support_source: "face:min_x".into(),
            load_source: "opposite_face".into(),
            force_n: [0.0, 0.0, -5.0],
            load_point_mm: [60.0, 5.0, 5.0],
            support_point_mm: [0.0, 5.0, 5.0],
            layer_normal: [0.0, 0.0, 1.0],
            max_stress_mpa: 10.0,
            max_layer_peel_mpa: 2.0,
            max_layer_shear_mpa: 0.0,
            max_deflection_mm: Some(0.5),
            buckling_load_n: None,
            buckling_safety_factor: None,
            min_safety_factor: None,
            effective_yield_mpa: 50.0,
            effective_layer_yield_mpa: 20.0,
            safety_factor: 5.0,
            layer_safety_factor: 10.0,
            critical_point_mm: [0.0, 5.0, 10.0],
            warnings: Vec::new(),
            summary: String::new(),
        }
    }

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
            (f32::INFINITY, Safety::Failing),
        ] {
            assert_eq!(
                Safety::of_with(factor, COMFORTABLE, StressConfidence::Approximate),
                safety,
                "{factor}"
            );
        }
    }

    #[test]
    fn report_safety_respects_confidence_min_sf_buckling_and_nan() {
        let mut report = sample_report();
        assert_eq!(Safety::of_report(&report), Safety::Safe);

        // Low confidence downgrades Safe to Unreliable, never bright Safe.
        report.confidence = StressConfidence::Low;
        assert_eq!(Safety::of_report(&report), Safety::Unreliable);
        assert_eq!(Safety::of_factor(5.0, &report), Safety::Unreliable);
        assert_eq!(Safety::of_factor(1.2, &report), Safety::Marginal);
        assert_eq!(Safety::of_factor(0.8, &report), Safety::Failing);

        // Custom min_safety_factor governs Safe vs Marginal.
        report.confidence = StressConfidence::Approximate;
        report.min_safety_factor = Some(6.0);
        assert_eq!(Safety::of_report(&report), Safety::Marginal);
        report.min_safety_factor = Some(0.8);
        report.safety_factor = 0.9;
        assert_eq!(Safety::of_report(&report), Safety::Failing);
        report.safety_factor = 1.05;
        assert_eq!(Safety::of_report(&report), Safety::Safe);

        // Buckling SF participates in report verdict.
        report.min_safety_factor = None;
        report.safety_factor = 5.0;
        report.buckling_safety_factor = Some(1.2);
        assert_eq!(Safety::of_report(&report), Safety::Marginal);
        report.buckling_safety_factor = Some(0.7);
        assert_eq!(Safety::of_report(&report), Safety::Failing);

        // NaN in any SF always yields Failing (even when other SFs are healthy).
        report.buckling_safety_factor = Some(f32::NAN);
        assert_eq!(Safety::of_report(&report), Safety::Failing);
    }

    #[test]
    fn huge_safety_factors_are_not_spelled_out() {
        assert_eq!(format_safety_factor(1.234), "1.23");
        assert_eq!(format_safety_factor(99.9), "99.90");
        assert_eq!(format_safety_factor(999.0), "over 100");
    }
}
