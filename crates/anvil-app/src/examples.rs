//! Test fixtures referencing the repository's example CAD scripts.

pub const PHONE_STAND_JS: &str = include_str!("../../../examples/phone_stand.js");
pub const MESHING_GEARS_JS: &str = include_str!("../../../examples/meshing_gears.js");
pub const PIXEL8_PRO_CASE_JS: &str = include_str!("../../../examples/pixel8_pro_magsafe_case.js");

pub const EXAMPLE_SCRIPTS: &[&str] = &[PHONE_STAND_JS, MESHING_GEARS_JS, PIXEL8_PRO_CASE_JS];
