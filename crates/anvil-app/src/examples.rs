//! Built-in parametric CAD example scripts bundled with the `anvil` binary.

pub const PHONE_STAND_JS: &str = include_str!("../../../examples/phone_stand.js");
pub const MESHING_GEARS_JS: &str = include_str!("../../../examples/meshing_gears.js");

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
];

pub fn default_example() -> &'static BuiltInExample {
    &BUILT_IN_EXAMPLES[0]
}
