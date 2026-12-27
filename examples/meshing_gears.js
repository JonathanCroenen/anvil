// Parametric 3D-printable meshing involute spur gear pair on a base plate
// with revolute + gear coupling joints and swept tooth clearance verification.

const mod       = param("module", 2.0, { min: 1.0, max: 4.0, step: 0.25, unit: "mm" });
const teethA    = param("teeth_drive", 16, { min: 10, max: 36, step: 1 });
const teethB    = param("teeth_driven", 24, { min: 10, max: 48, step: 1 });
const thickness = param("gear_thickness", 8.0, { min: 4, max: 20, step: 1, unit: "mm" });
const clearance = param("tooth_clearance", 0.25, { min: 0.0, max: 0.6, step: 0.05, unit: "mm" });
const bore      = param("shaft_diameter", 6.0, { min: 3, max: 12, step: 0.5, unit: "mm" });

const pitchR1 = (mod * teethA) / 2;
const pitchR2 = (mod * teethB) / 2;
const centerDist = pitchR1 + pitchR2 + clearance;

const plateThick = 5.0;
const shaftH = plateThick + thickness + 3.0;
const shaftClearance = 0.25;

// Baseplate with two integral mounting posts
const baseW = centerDist + pitchR1 + pitchR2 + 16;
const baseD = Math.max(pitchR1, pitchR2) * 2 + 16;
const basePlate = roundedBox(baseW, baseD, plateThick, 4.0)
  .translate(centerDist / 2 - baseW / 2, -baseD / 2, 0)
  .union(cylinder(bore / 2 - shaftClearance, shaftH, 32))
  .union(cylinder(bore / 2 - shaftClearance, shaftH, 32).translate(centerDist, 0, 0));

// Involute spur gears (built-in primitive generates exact per-tooth convex colliders too!)
const gearA = spurGear({
  teeth: Math.round(teethA),
  module: mod,
  thickness: thickness,
  bore: bore,
  clearance: clearance,
}).translate(0, 0, plateThick + 0.4);

// Phase-align driven gear so teeth mesh cleanly at t = 0 (even teeth need a half-pitch offset)
const drivenCount = Math.round(teethB);
const phaseDeg = drivenCount % 2 === 0 ? 180.0 / drivenCount : 0.0;
const gearB = spurGear({
  teeth: Math.round(teethB),
  module: mod,
  thickness: thickness,
  bore: bore,
  clearance: clearance,
})
  .rotate(0, 0, phaseDeg)
  .translate(centerDist, 0, plateThick + 0.4);

assembly("meshing_gears")
  .part("base_plate", basePlate, {
    material: "PLA",
    infill: 0.25,
    color: "#64748b",
    fixed: true,
    explode_dir: [0, 0, -1],
  })
  .part("gear_drive", gearA, {
    material: "PLA",
    infill: 0.30,
    color: "#f97316",
    explode_dir: [0, 0, 1],
  })
  .part("gear_driven", gearB, {
    material: "PLA",
    infill: 0.30,
    color: "#10b981",
    explode_dir: [0, 0, 1.5],
  })
  .joint({
    name: "shaft_drive",
    kind: "revolute",
    parent: "base_plate",
    child: "gear_drive",
    anchor: [0, 0, plateThick + 0.4 + thickness / 2],
    axis: [0, 0, 1],
    motor_velocity: 3.14159,
    motor_max_force: 2.0,
  })
  .joint({
    name: "shaft_driven",
    kind: "revolute",
    parent: "base_plate",
    child: "gear_driven",
    anchor: [centerDist, 0, plateThick + 0.4 + thickness / 2],
    axis: [0, 0, 1],
  })
  .joint({
    name: "mesh_coupling",
    kind: "gear",
    parent: "gear_drive",
    child: "gear_driven",
    anchor: [pitchR1, 0, plateThick + 0.4 + thickness / 2],
    axis: [0, 0, 1],
    gear_ratio: -Math.round(teethA) / Math.round(teethB),
  })
  .scene("Motorized Kinematics", {
    description: "Watch the 16:24 gear train spin smoothly under motor drive",
    gravity: false,
    ground_plane: false,
    contact_mode: "kinematic_coupled",
    motors: true,
    view: "iso",
  })
  .scene("Hand Crank (Full Contact)", {
    description: "Grab either gear by hand to test real tooth-to-tooth meshing",
    gravity: false,
    ground_plane: false,
    contact_mode: "full_contact",
    motors: false,
    view: "top",
  })
  .test("gear_drive_test", {
    duration_s: 2.0,
    gravity: false,
    ground_plane: false,
    check_interference: true,
    min_clearance_mm: 0.15,
    contact_mode: "hybrid",
    expect: [
      { part: "gear_driven", min_rotation_deg: 180 },
    ],
  })
  .stress("drive_tooth_load", {
    part: "gear_drive",
    force_n: [0, 15, 0],
    support: "auto",
    description: "15 N tangential tooth mesh load on the 16T drive gear",
  })
  .stress("driven_tooth_load", {
    part: "gear_driven",
    force_n: [0, -15, 0],
    support: "auto",
    description: "15 N reacting tooth load on the 24T driven gear",
  })
  .step("Place base plate", {
    parts: ["base_plate"],
    instruction: "Set `base_plate` flat on the workbench with both integral shaft posts facing up.",
    slide_dir: [0, 0, -1],
  })
  .step("Slide drive gear onto left shaft", {
    parts: ["gear_drive"],
    instruction: "Drop the 16T orange `gear_drive` straight down onto the left mounting post.",
    slide_dir: [0, 0, 1],
  })
  .step("Mesh driven gear onto right shaft", {
    parts: ["gear_driven"],
    instruction: "Align the 24T green `gear_driven` teeth with `gear_drive` and slide it onto the right post.",
    slide_dir: [0, 0, 1],
  });
