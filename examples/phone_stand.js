// Parametric 3D-printable phone stand with charging cable pass-through,
// a 200g phone payload, and a tipping stability sweep test.

const baseLength = param("base_length", 96, { min: 55, max: 140, step: 2, unit: "mm", description: "Front-to-back footprint" });
const width      = param("width", 72, { min: 50, max: 110, step: 2, unit: "mm", description: "Stand width" });
const tiltDeg    = param("tilt_angle", 65, { min: 45, max: 80, step: 1, unit: "deg", description: "Backrest angle from horizontal" });
const wall       = param("wall_thickness", 5, { min: 3, max: 10, step: 0.5, unit: "mm" });
const lipHeight  = param("lip_height", 14, { min: 8, max: 24, step: 1, unit: "mm" });
const cableSlot  = param("cable_slot_width", 18, { min: 10, max: 30, step: 1, unit: "mm" });

const backH = 95;
const leanDeg = 90 - tiltDeg; // lean backward from vertical (+Z toward +Y via negative X rotation)
const leanRad = (leanDeg * Math.PI) / 180;

const base = box(width, baseLength, wall)
  .translate(-width / 2, -baseLength / 2, 0);

// Front retaining lip at the front edge of the base
const lipY = -baseLength / 2;
const lip = box(width, wall, lipHeight)
  .translate(-width / 2, lipY, wall);

// Angled backrest leaning backward (+Y) behind the cradle pocket
const cradleY = lipY + wall + 14;
const backPlate = box(width, wall, backH)
  .translate(-width / 2, 0, 0)
  .rotate(-leanDeg, 0, 0)
  .translate(0, cradleY, wall);

// Rear triangular gusset ribs behind the backrest (in YZ plane, extruded along X)
const gussetH = Math.min(backH * 0.65, 62);
const backTopY = cradleY + wall * Math.cos(leanRad) + gussetH * Math.sin(leanRad);
const backTopZ = wall + gussetH * Math.cos(leanRad);
const rearY = baseLength / 2;
const gussetStartY = cradleY + wall * 0.5;
const gussetProfile = polygon([
  [gussetStartY, wall],
  [rearY, wall],
  [Math.min(backTopY, rearY - 2), backTopZ],
]);
// Extrude along Z by `wall`, then rotate so polygon's X->world Y, polygon's Y->world Z, extrude Z->world X
const gusset = gussetProfile
  .extrude(wall)
  .rotate(90, 0, 90);

const leftGusset  = gusset.translate(-width / 2, 0, 0);
const rightGusset = gusset.translate(width / 2 - wall, 0, 0);

// Charging cable pass-through slot in the front lip & lower cradle
const cableCutout = box(cableSlot, 32, lipHeight + 18)
  .translate(-cableSlot / 2, lipY - 2, wall + 2);

// Trim anything below Z=0 so the base prints completely flat on the build plate
const buildVolume = box(500, 500, 500).translate(-250, -250, 0);

const stand = base
  .union(lip)
  .union(backPlate)
  .union(leftGusset)
  .union(rightGusset)
  .subtract(cableCutout)
  .intersect(buildVolume);

// 200g phone payload (78mm wide x 10mm thick x 155mm tall) resting just in front of backrest
const phone = box(78, 10, 155)
  .translate(-39, -10.6, 1.5)
  .rotate(-leanDeg, 0, 0)
  .translate(0, cradleY, wall);

assembly("phone_stand")
  .part("stand", stand, {
    material: "PLA",
    infill: 0.25,
    color: "#3b82f6",
  })
  .payload("phone", phone, {
    mass_g: 200,
    color: "#1e293b",
    material: "aluminum",
  })
  .scene("Desk Stability", {
    description: "Phone resting on the stand — poke or drag the phone to test tipping balance",
    gravity: true,
    ground_plane: true,
    ground_friction: 0.65,
    motors: false,
    view: "iso",
  })
  .test("tip_stability", {
    duration_s: 2.0,
    gravity: true,
    ground_plane: true,
    ground_friction: 0.65,
    pushes: [
      {
        target: "phone",
        dir: [0, 1, 0],
        force_n: 2.0,
        start_s: 0.5,
        duration_s: 0.6,
      },
    ],
    expect: [
      { part: "stand", max_tilt_deg: 20 },
      { part: "phone", max_tilt_deg: 20 },
    ],
    sweep_forces_n: [1.0, 2.0, 3.0, 5.0],
  })
  .stress("backrest_push", {
    part: "stand",
    force_n: [0, 12, -4],
    support: "bed_contact",
    description: "12.6 N firm tap against the upper backrest while standing on a desk",
  })
  .stress("heavy_screen_press", {
    part: "stand",
    force_n: [0, 25, -8],
    support: "bed_contact",
    description: "26.2 N heavy press stress check above the gusset termination",
  });
