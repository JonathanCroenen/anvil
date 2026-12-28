//! Compact JSON descriptions of designs and simulation results.

use anvil_core::{Aabb3, Assembly, InterferenceEvent, ParamOverrides, Part, PartStats, SimResult};
use serde::Serialize;
use serde_json::{Map, Value, json};

/// Interference events listed per simulation. The deepest ones are kept.
const MAX_EVENTS: usize = 20;

pub fn assembly(assembly: &Assembly) -> Map<String, Value> {
    let parts: Vec<Value> = assembly.parts.iter().map(part).collect();
    let mut map = object(without_nulls(json!({
        "name": assembly.name,
        "params": assembly.params,
        "parts": parts,
        "joints": assembly.joints,
        "tests": assembly.tests,
        "stress_cases": assembly.stress_cases,
        "bom_count": assembly.bom.len(),
        "build_step_count": assembly.build_steps.len(),
    })));
    if !assembly.physics_scenes.is_empty() {
        map.insert(
            "scenes".into(),
            without_nulls(json!(assembly.physics_scenes)),
        );
    }
    if !assembly.bom.is_empty() {
        map.insert("bom".into(), without_nulls(json!(assembly.bom)));
    }
    map
}

fn part(part: &Part) -> Value {
    json!({
        "name": part.name,
        "is_payload": part.is_payload,
        "fixed": part.fixed,
        "material": part.material.name,
        "infill": part.infill,
        "color": hex_color(part.color),
        "collider_kind": part.collider_hint.kind_name(),
        "stats": part.stats,
    })
}

/// Measurements of one part.
pub fn part_stats(part: &Part) -> Value {
    #[derive(Serialize)]
    struct Named<'a> {
        name: &'a str,
        is_payload: bool,
        #[serde(flatten)]
        stats: &'a PartStats,
    }
    let named = Named {
        name: &part.name,
        is_payload: part.is_payload,
        stats: &part.stats,
    };
    without_nulls(json!(named))
}

/// Bounds with their size, or null when nothing is inside.
pub fn bounds(bounds: &Aabb3) -> Value {
    if !bounds.is_valid() {
        return Value::Null;
    }
    json!({ "min": bounds.min, "max": bounds.max, "size": bounds.size() })
}

/// Everything about a result except the poses of its keyframes.
pub fn simulation(result: &SimResult) -> Map<String, Value> {
    let mut events: Vec<&InterferenceEvent> = result.interference_events.iter().collect();
    events.sort_by(|a, b| a.signed_distance_mm.total_cmp(&b.signed_distance_mm));
    events.truncate(MAX_EVENTS);
    events.sort_by(|a, b| a.time_s.total_cmp(&b.time_s));
    object(json!({
        "test_name": result.test_name,
        "duration_s": result.duration_s,
        "contact_mode": result.contact_mode,
        "status": result.status,
        "diverged": result.diverged,
        "summary": result.summary,
        "part_summaries": result.part_summaries,
        "force_sweep": result.force_sweep,
        "interference_events": events,
        "interference_event_count": result.interference_events.len(),
        "min_observed_clearance_mm": result.min_observed_clearance_mm,
        "pair_clearances": result.pair_clearances,
        "clearance_snapshots": result.clearance_snapshots,
        "resolved": result.resolved,
        "warnings": result.warnings,
        "failures": result.failures,
        "keyframe_count": result.keyframes.len(),
    }))
}

/// Overrides that the script did not take over as given.
pub fn override_warnings(assembly: &Assembly, overrides: &ParamOverrides) -> Vec<String> {
    let warning = |(name, requested): (&String, &f64)| {
        let Some(param) = assembly.params.iter().find(|p| &p.name == name) else {
            return Some(format!("the script has no parameter '{name}'"));
        };
        (!same_value(param.value, *requested)).then(|| {
            format!(
                "'{name}' was set to {requested} but is limited to {}",
                param.value
            )
        })
    };
    overrides.iter().filter_map(warning).collect()
}

/// Keeps only overrides for parameters declared by `assembly`, clamped to their evaluated values.
pub fn normalize_overrides(assembly: &Assembly, overrides: &ParamOverrides) -> ParamOverrides {
    overrides
        .keys()
        .filter_map(|name| {
            assembly
                .params
                .iter()
                .find(|p| &p.name == name)
                .map(|param| (name.clone(), param.value))
        })
        .collect()
}

/// Whether the same script with `overrides` would give the parameter values of `assembly`.
pub fn overrides_match(assembly: &Assembly, overrides: &ParamOverrides) -> bool {
    assembly.params.iter().all(|param| {
        let value = overrides.get(&param.name).map_or(param.default, |v| {
            v.max(param.min.unwrap_or(f64::NEG_INFINITY))
                .min(param.max.unwrap_or(f64::INFINITY))
        });
        same_value(param.value, value)
    })
}

/// Whether two parameter values are equal. Values that went through JSON can differ in the last
/// digit.
fn same_value(value: f64, other: f64) -> bool {
    (other - value).abs() <= 1e-9 * value.abs().max(1.0)
}

/// Rounds away floating point noise, which costs tokens without carrying information.
pub fn tidy(value: Value) -> Value {
    match value {
        Value::Number(ref number) if number.is_f64() => number
            .as_f64()
            .and_then(|x| serde_json::Number::from_f64(round(x)))
            .map_or(value, Value::Number),
        Value::Array(items) => items.into_iter().map(tidy).collect(),
        Value::Object(fields) => fields.into_iter().map(|(k, v)| (k, tidy(v))).collect(),
        other => other,
    }
}

/// Six significant digits, but at least three decimals.
fn round(x: f64) -> f64 {
    if x.abs() < 1e-6 {
        return 0.0;
    }
    let decimals = (5 - x.abs().log10().floor() as i32).max(3);
    let scale = 10_f64.powi(decimals);
    let rounded = (x * scale).round() / scale;
    if rounded.is_finite() { rounded } else { x }
}

fn without_nulls(value: Value) -> Value {
    match value {
        Value::Array(items) => items.into_iter().map(without_nulls).collect(),
        Value::Object(fields) => fields
            .into_iter()
            .filter(|(_, v)| !v.is_null())
            .map(|(k, v)| (k, without_nulls(v)))
            .collect(),
        other => other,
    }
}

fn object(value: Value) -> Map<String, Value> {
    match value {
        Value::Object(fields) => fields,
        other => Map::from_iter([("value".to_string(), other)]),
    }
}

fn hex_color(color: [f32; 4]) -> String {
    let [r, g, b, a] = color.map(|c| (c.clamp(0.0, 1.0) * 255.0).round() as u8);
    if a == u8::MAX {
        format!("#{r:02x}{g:02x}{b:02x}")
    } else {
        format!("#{r:02x}{g:02x}{b:02x}{a:02x}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use anvil_core::{ContactMode, ParamDef, SimStatus};

    #[test]
    fn tidy_removes_float_noise_but_keeps_values() {
        for (x, expected) in [
            (f64::from(0.2_f32), 0.2),
            (f64::from(-4.371_139e-8_f32), 0.0),
            (f64::from(12345.678_f32), 12345.678),
            (1.0 / 240.0, 0.004_166_67),
            (7_654_321.0, 7_654_321.0),
            (-96.0, -96.0),
            (1e300, 1e300),
        ] {
            assert_eq!(tidy(json!(x)), json!(expected), "{x}");
        }
        assert_eq!(
            tidy(json!({ "a": [0.1_f32, 3], "b": null })).to_string(),
            r#"{"a":[0.1,3],"b":null}"#
        );
    }

    #[test]
    fn nulls_are_dropped_from_nested_objects() {
        let value = json!({ "a": null, "b": [{ "c": null, "d": 1 }] });
        assert_eq!(without_nulls(value), json!({ "b": [{ "d": 1 }] }));
    }

    #[test]
    fn colors_show_alpha_only_when_translucent() {
        assert_eq!(hex_color([1.0, 0.5, 0.0, 1.0]), "#ff8000");
        assert_eq!(hex_color([0.0, 0.0, 0.0, 0.5]), "#00000080");
    }

    #[test]
    fn empty_bounds_are_null() {
        assert_eq!(bounds(&Aabb3::empty()), Value::Null);
    }

    fn with_width(value: f64) -> Assembly {
        Assembly {
            params: vec![ParamDef {
                name: "width".into(),
                default: 40.0,
                value,
                min: Some(20.0),
                max: Some(80.0),
                step: None,
                unit: None,
                description: None,
            }],
            ..Assembly::default()
        }
    }

    fn overrides(pairs: &[(&str, f64)]) -> ParamOverrides {
        pairs.iter().map(|(k, v)| (k.to_string(), *v)).collect()
    }

    #[test]
    fn overrides_match_when_they_give_the_same_values() {
        let default = with_width(40.0);
        assert!(overrides_match(&default, &overrides(&[])));
        assert!(overrides_match(
            &default,
            &overrides(&[("width", 40.0), ("other", 1.0)])
        ));
        assert!(!overrides_match(&default, &overrides(&[("width", 41.0)])));

        let widest = with_width(80.0);
        assert!(overrides_match(&widest, &overrides(&[("width", 500.0)])));
        assert!(!overrides_match(&widest, &overrides(&[])));
    }

    #[test]
    fn unknown_and_limited_overrides_are_reported() {
        let assembly = with_width(80.0);
        assert!(override_warnings(&assembly, &overrides(&[("width", 80.0)])).is_empty());
        let warnings = override_warnings(&assembly, &overrides(&[("widht", 1.0), ("width", 95.0)]));
        assert_eq!(
            warnings,
            [
                "the script has no parameter 'widht'",
                "'width' was set to 95 but is limited to 80"
            ]
        );
    }

    #[test]
    fn normalize_overrides_drops_unknown_and_clamps_values() {
        let assembly = with_width(80.0);
        let normalized =
            normalize_overrides(&assembly, &overrides(&[("widht", 1.0), ("width", 95.0)]));
        assert_eq!(normalized, overrides(&[("width", 80.0)]));
        assert!(override_warnings(&assembly, &normalized).is_empty());
    }

    #[test]
    fn only_the_deepest_events_are_listed_in_time_order() {
        let events = (0..50).map(|i| InterferenceEvent {
            time_s: i as f32,
            part_a: "a".into(),
            part_b: "b".into(),
            signed_distance_mm: -(i as f32),
        });
        let result = SimResult {
            test_name: "t".into(),
            duration_s: 1.0,
            contact_mode: ContactMode::Hybrid,
            status: SimStatus::Failed,
            diverged: false,
            summary: String::new(),
            part_summaries: Vec::new(),
            force_sweep: Vec::new(),
            interference_events: events.collect(),
            min_observed_clearance_mm: None,
            pair_clearances: Vec::new(),
            clearance_snapshots: 42,
            resolved: anvil_core::SimResolvedInfo::default(),
            warnings: Vec::new(),
            failures: Vec::new(),
            keyframes: Vec::new(),
        };
        let summary = simulation(&result);
        let listed = summary["interference_events"].as_array().unwrap();
        assert_eq!(listed.len(), MAX_EVENTS);
        assert_eq!(listed[0]["time_s"], json!(30.0));
        assert_eq!(listed[19]["time_s"], json!(49.0));
        assert_eq!(summary["interference_event_count"], json!(50));
        assert_eq!(summary["status"], json!("failed"));
        assert_eq!(summary["diverged"], json!(false));
        assert_eq!(summary["warnings"], json!([]));
        assert_eq!(summary["failures"], json!([]));
        assert!(!summary.contains_key("keyframes"));
    }
}
