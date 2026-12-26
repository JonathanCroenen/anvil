//! Built-in parametric CAD example scripts bundled with the `anvil` binary.

pub const PHONE_STAND_JS: &str = include_str!("../../../examples/phone_stand.js");
pub const MESHING_GEARS_JS: &str = include_str!("../../../examples/meshing_gears.js");
pub const PIXEL8_PRO_CASE_JS: &str = include_str!("../../../examples/pixel8_pro_magsafe_case.js");

#[derive(Debug, Clone, Copy)]
pub struct BuiltInExample {
    pub id: &'static str,
    pub label: &'static str,
    pub script: &'static str,
}

pub const BUILT_IN_EXAMPLES: &[BuiltInExample] = &[
    BuiltInExample {
        id: "phone_stand",
        label: "Phone Stand",
        script: PHONE_STAND_JS,
    },
    BuiltInExample {
        id: "meshing_gears",
        label: "Meshing Gears",
        script: MESHING_GEARS_JS,
    },
    BuiltInExample {
        id: "pixel8_pro_case",
        label: "Pixel 8 Pro MagSafe Case",
        script: PIXEL8_PRO_CASE_JS,
    },
];

pub fn default_example() -> &'static BuiltInExample {
    &BUILT_IN_EXAMPLES[0]
}
