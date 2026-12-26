// Parametric 3D-printable phone stand with charging cable pass-through,
// a 200g phone payload, and a tipping stability sweep test.

const baseLength = param("base_length", 92, { min: 55, max: 140, step: 2, unit: "mm", description: "Front-to-back footprint" });
const width      = param("width", 72, { min: 50, max: 110, step: 2, unit: "mm", description: "Stand width" });
const tiltDeg    = param("tilt_angle", 65, { min: 45, max: 80, step: 1, unit: "deg", description: "Backrest angle from horizontal" });
const wall       = param("wall_thickness", 5, { min: 3, max: 10, step: 0.5, unit: "mm" });
const lipHeight  = param("lip_height", 14, { min: 8, max: 24, step: 1, unit: "mm" });
const cableSlot  = param("cable_slot_width", 18, { min: 10, max: 30, step: 1, unit: "mm" });

// Build side profile in 2D (X = front-to-back, Y = height) and extrude along width,
// then orient Z-up with stand resting cleanly on Z = 0.
const backH = 95;
const rad = (tiltDeg * Math.PI) / 180;
const dx = backH / Math.tan(rad);

const base = box(width, baseLength, wall)
  .translate(-width / 2, -baseLength / 2, 0);

// Front cradle shelf & lip
const shelfY = -baseLength / 2 + 16;
const lip = box(width, wall, lipHeight)
  .translate(-width / 2, shelfY - wall, wall);

// Angled backrest positioned behind the cradle
const backPlate = box(width, wall, backH)
  .translate(-width / 2, 0, 0)
  .rotate(90 - tiltDeg, 0, 0)
  .translate(0, shelfY + 12, wall);

// Side gusset ribs for stiffness & rear stability
const gussetLen = Math.min(baseLength - 22, dx + 22);
const gussetPts = [
  [0, 0],
  [gussetLen, 0],
  [0, Math.min(backH * 0.55, 52)],
];
const gusset = polygon(gussetPts)
  .extrude(wall)
  .rotate(90, 0, 90)
  .translate(0, shelfY + 14, wall);

const leftGusset  = gusset.translate(-width / 2, 0, 0);
const rightGusset = gusset.translate(width / 2 - wall, 0, 0);

// Cable routing cutout through front lip and lower backrest
const cableCutout = box(cableSlot, baseLength, lipHeight + 24)
  .translate(-cableSlot / 2, shelfY - wall - 5, wall + 2);

const stand = base
  .union(lip)
  .union(backPlate)
  .union(leftGusset)
  .union(rightGusset)
  .subtract(cableCutout);

// Phone proxy payload (78mm wide x 10mm thick x 155mm tall, 200g) resting against the backrest
const phone = box(78, 10, 155)
  .translate(-39, -10, 0)
  .rotate(90 - tiltDeg, 0, 0)
  .translate(0, shelfY + 11, wall + 2);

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
    sweep_forces_n: [1.0, 2.0, 3.0, 5.0],
  });
