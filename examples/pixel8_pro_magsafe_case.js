// Google Pixel 8 Pro — MagSafe + Flush U-Frame Kickstand 3D-Printable Case
// Real Pixel 8 Pro dimensions: 162.6 x 76.5 x 8.8 mm (213 g), camera visor +3.2 mm,
// MagSafe ring (OD 55 mm, ID 45 mm) centered 80 mm from bottom edge.
//
// Coordinates in local (flat print) frame:
//   X: phone length (-L/2 .. +L/2), USB-C at -X, camera visor at +X
//   Y: phone width  (0 .. outerW), bottom long edge (standing edge) at Y = 0
//   Z: thickness    (0 = outer back face resting on print bed, +Z = screen side)

const wall          = param("wall_mm", 2.0, { min: 1.4, max: 3.2, step: 0.2, unit: "mm", description: "Side perimeter wall thickness" });
const backThick     = param("back_thickness_mm", 4.2, { min: 3.6, max: 5.2, step: 0.2, unit: "mm", description: "Back plate thickness (recesses 3.2 mm camera visor, MagSafe pocket & flush kickstand)" });
const fitGap        = param("fit_clearance_mm", 0.35, { min: 0.20, max: 0.60, step: 0.05, unit: "mm", description: "Radial fit clearance around Pixel 8 Pro" });
const hingeGap      = param("hinge_clearance_mm", 0.30, { min: 0.20, max: 0.50, step: 0.05, unit: "mm", description: "FDM clearance between kickstand ears and case hinge knuckles" });
const viewAngle     = param("viewing_angle_deg", 48, { min: 42, max: 58, step: 1, unit: "deg", description: "Landscape screen viewing angle from desk" });
const kickstandOpen = param("kickstand_open_pct", 100, { min: 0, max: 100, step: 5, unit: "%", description: "0% = folded completely flush into case back, 100% = deployed desk stand" });
const printPose     = param("print_pose", 0, { min: 0, max: 1, step: 1, description: "0 = standing desk pose (balance & FEA tests), 1 = flat print-bed orientation" });

// Real Pixel 8 Pro body dimensions
const phoneL = 162.6;
const phoneW = 76.5;
const phoneT = 8.8;
const phoneR = 11.0;

// Camera visor (centered ~23.5 mm down from top edge, 15 mm tall, protruding 3.2 mm on back)
const visorH = 15.0;
const visorProtrusion = 3.2;
const visorCenterX = phoneL / 2 - 23.5 - visorH / 2; // +50.3 mm

// Outer case shell dimensions
const cavL = phoneL + 2 * fitGap;
const cavW = phoneW + 2 * fitGap;
const outerL = cavL + 2 * wall;
const outerW = cavW + 2 * wall;
const outerR = phoneR + wall;
const lipHeight = 1.2;
const phoneZ0 = backThick + 0.25;
const caseDepth = phoneZ0 + phoneT + 0.05 + lipHeight;
const caseCenterY = outerW / 2;

// MagSafe ring (OD 55 mm, ID 45 mm, 0.8 mm thick) centered 80 mm from bottom edge
const magCenterX = -phoneL / 2 + 80.0; // -1.3 mm
const magCenterY = caseCenterY;        // 40.6 mm (horizontally & vertically centered on coil)
const magPocketOuterR = 27.9;
const magPocketInnerR = 22.1;
const magPocketDepth = 1.2;

// Flush U-frame kickstand geometry (symmetrically centered around MagSafe ring,
// completely clear of both the MagSafe pocket and the camera visor window)
const hingeY = 66.0;
const footY = 4.0;
const legLen = hingeY - footY; // 62.0 mm long legs
const armOffsetX = 34.5;
const leftArmX = magCenterX - armOffsetX;   // -35.8 mm
const rightArmX = magCenterX + armOffsetX;  // +33.2 mm
const armW = 7.0;
const crossbarH = 7.0;
const legThick = 3.8;
const pinDia = 1.6;
const pinBoreR = pinDia / 2 + 0.10;
const earR = legThick / 2;
const hingeZ = earR;

// Helper: XY-centered rounded rectangle profile
const cRoundedRect = (w, h, r, segs) => roundedRect(w, h, r, segs).translate(-w / 2, -h / 2);

// --- 1. Build Case Body (100% flat back on Z = 0, support-free printability) ---
const outerShell = cRoundedRect(outerL, outerW, outerR, 48)
  .extrude(caseDepth)
  .translate(0, caseCenterY, 0);

// Interior cavity holding the Pixel 8 Pro
const phoneCavity = cRoundedRect(cavL, cavW, phoneR + fitGap, 48)
  .extrude(phoneT + 0.35)
  .translate(0, caseCenterY, backThick);

// 40-degree chamfered screen retention lip (starts cleanly above phone top, support-free)
const lipStartZ = phoneZ0 + phoneT + 0.05;
const lipBottom = cRoundedRect(cavL, cavW, phoneR + fitGap, 48)
  .extrude(0.08)
  .translate(0, caseCenterY, lipStartZ - 0.04);
const lipTop = cRoundedRect(cavL - 1.8, cavW - 1.8, phoneR + fitGap - 0.9, 48)
  .extrude(0.08)
  .translate(0, caseCenterY, lipStartZ + lipHeight - 0.04);
const screenLipChamfer = hull(lipBottom, lipTop);
const screenClearance = cRoundedRect(cavL - 1.8, cavW - 1.8, phoneR + fitGap - 0.9, 48)
  .extrude(3.0)
  .translate(0, caseCenterY, lipStartZ + lipHeight - 0.04);

// Camera visor vertical cutout through backplate (flush with interior cavity width, zero overhang)
const visorWindow = cRoundedRect(visorH + 2.0, cavW, 3.0, 24)
  .extrude(backThick + 2.0)
  .translate(visorCenterX, caseCenterY, -1.0);

// Internal MagSafe magnet ring pocket facing +Z (printed face-up with 0-degree overhang)
const magRingPocket = circle(magPocketOuterR, 64)
  .subtract(circle(magPocketInnerR, 64))
  .extrude(magPocketDepth + 0.5)
  .translate(magCenterX, magCenterY, backThick - magPocketDepth);

// Open-top side button cutouts on +Y rail: Power (97 mm from bottom) & Volume (76 mm from bottom)
const powerX = -phoneL / 2 + 97.0;
const volX = -phoneL / 2 + 76.0;
const powerCut = cRoundedRect(11.0, wall + 3.0, 1.5, 16)
  .extrude(phoneT + lipHeight + 2.0)
  .translate(powerX, outerW - wall / 2, backThick + 1.8);
const volCut = cRoundedRect(21.0, wall + 3.0, 1.5, 16)
  .extrude(phoneT + lipHeight + 2.0)
  .translate(volX, outerW - wall / 2, backThick + 1.8);

// Bottom edge (-X) open-top USB-C + speaker relief cutout
const bottomPortCut = cRoundedRect(wall + 3.0, 54.0, 2.0, 16)
  .extrude(phoneT + lipHeight + 2.0)
  .translate(-outerL / 2 + wall / 2, caseCenterY, backThick + 1.4);

// Clean U-shaped through-channel for the flush kickstand (0-degree vertical walls -> zero overhang)
const slotGap = hingeGap;
const leftTrackCut = box(armW + 2 * slotGap, legLen + earR + 0.6 + slotGap, backThick + 2.0, { centered: true })
  .translate(leftArmX, (footY - slotGap + hingeY + earR + 0.6) / 2, backThick / 2);
const rightTrackCut = box(armW + 2 * slotGap, legLen + earR + 0.6 + slotGap, backThick + 2.0, { centered: true })
  .translate(rightArmX, (footY - slotGap + hingeY + earR + 0.6) / 2, backThick / 2);
const crossTrackCut = box(rightArmX - leftArmX + armW + 2 * slotGap, crossbarH + 2 * slotGap, backThick + 2.0, { centered: true })
  .translate(magCenterX, footY + crossbarH / 2, backThick / 2);
const kickstandSlot = union(leftTrackCut, rightTrackCut, crossTrackCut);

// M1.6 hinge pin bores drilled through the solid case knuckles flanking each arm
const pinSpanLeft = 14.0;
const pinSpanRight = 14.0;
const leftPinBore = cylinder(pinBoreR, pinSpanLeft, 24)
  .rotate(0, 90, 0)
  .translate(leftArmX - pinSpanLeft / 2, hingeY, hingeZ);
const rightPinBore = cylinder(pinBoreR, pinSpanRight, 24)
  .rotate(0, 90, 0)
  .translate(rightArmX - pinSpanRight / 2, hingeY, hingeZ);

const caseBody = outerShell
  .sub(phoneCavity)
  .sub(screenLipChamfer)
  .sub(screenClearance)
  .sub(visorWindow)
  .sub(magRingPocket)
  .sub(powerCut)
  .sub(volCut)
  .sub(bottomPortCut)
  .sub(kickstandSlot)
  .sub(leftPinBore)
  .sub(rightPinBore);

// --- 2. Build Flush U-Frame Kickstand (flat on Z = 0, hinge axis at y = hingeY, z = hingeZ) ---
const armBodyH = legLen;
const leftArm = box(armW, armBodyH, legThick, { centered: true })
  .translate(leftArmX, footY + armBodyH / 2, legThick / 2);
const rightArm = box(armW, armBodyH, legThick, { centered: true })
  .translate(rightArmX, footY + armBodyH / 2, legThick / 2);
const crossbar = cRoundedRect(rightArmX - leftArmX + armW, crossbarH, 2.0, 16)
  .extrude(legThick)
  .translate(magCenterX, footY + crossbarH / 2, 0);
const leftEar = cylinder(earR, armW, 28)
  .rotate(0, 90, 0)
  .translate(leftArmX - armW / 2, hingeY, hingeZ);
const rightEar = cylinder(earR, armW, 28)
  .rotate(0, 90, 0)
  .translate(rightArmX - armW / 2, hingeY, hingeZ);

const kickstandLocal = union(leftArm, rightArm, crossbar, leftEar, rightEar)
  .sub(leftPinBore)
  .sub(rightPinBore);

// --- 3. Build Reference Payloads (Pixel 8 Pro 213 g + MagSafe N52 Magnet Ring 8 g) ---
const phoneBody = cRoundedRect(phoneL, phoneW, phoneR, 40)
  .extrude(phoneT)
  .translate(0, caseCenterY, phoneZ0);
const phoneVisor = cRoundedRect(visorH, phoneW - 1.0, 2.8, 20)
  .extrude(visorProtrusion)
  .translate(visorCenterX, caseCenterY, phoneZ0 - visorProtrusion);
const phoneLocal = phoneBody.add(phoneVisor);

const magRingLocal = circle(27.5, 64)
  .subtract(circle(22.5, 64))
  .extrude(0.8)
  .translate(magCenterX, magCenterY, backThick - magPocketDepth + 0.22);

// --- 4. Compute Standing Desk Pose & Foldable Hinge Kinematics ---
const tiltRad = (viewAngle * Math.PI) / 180;
const hingeWorldY = hingeY * Math.cos(tiltRad) - hingeZ * Math.sin(tiltRad);
const hingeWorldZ = hingeY * Math.sin(tiltRad) + hingeZ * Math.cos(tiltRad);

// Exact deployed kickstand angle so bottom crossbar rests cleanly at Z = 0
const sinAlpha = Math.min(0.95, (hingeWorldZ - 0.20) / legLen);
const alphaDeg = (Math.asin(sinAlpha) * 180) / Math.PI;
const fullDeployRotDeg = 180.0 - alphaDeg;
const fullSpreadDeg = fullDeployRotDeg - viewAngle;

// Current kickstand angle from kickstand_open_pct (0% = flush stowed at viewAngle, 100% = deployed)
const openFrac = kickstandOpen / 100.0;
const currentKickRotDeg = viewAngle + fullSpreadDeg * openFrac;
// Revolute joint limits relative to the current initial pose:
// allows full closing down to flush (0%) and full opening up to the deployed mechanical stop (100%).
const closeLimitRad = -((fullSpreadDeg * openFrac) * Math.PI) / 180;
const openLimitRad = ((fullSpreadDeg * (1.0 - openFrac)) * Math.PI) / 180 + 0.02;

const kickstandCentered = kickstandLocal.translate(0, -hingeY, -hingeZ);

const asm = assembly("pixel8_pro_magsafe_case");

if (printPose >= 0.5) {
  asm
    .part("case_body", caseBody, {
      material: "PETG",
      infill: 0.30,
      color: "#1e293b",
      explode_dir: [0, 0, 0],
    })
    .part("kickstand", kickstandLocal.translate(0, -legLen - 16.0, 0), {
      material: "PETG",
      infill: 0.80,
      color: "#f97316",
      explode_dir: [0, -1, 0],
    });
} else {
  const casePose = { at: [0, 0, 0], rot: [viewAngle, 0, 0] };
  const kickPose = { at: [0, hingeWorldY, hingeWorldZ], rot: [currentKickRotDeg, 0, 0] };
  const footWorldY = hingeWorldY + legLen * Math.cos((alphaDeg * Math.PI) / 180);

  asm
    .part("case_body", caseBody, {
      material: "PETG",
      infill: 0.30,
      color: "#1e293b",
      ...casePose,
      explode_dir: [0, 0, 0],
    })
    .part("kickstand", kickstandCentered, {
      material: "PETG",
      infill: 0.80,
      color: "#f97316",
      ...kickPose,
      explode_dir: [0, 1, -0.2],
    })
    .payload("magsafe_ring", magRingLocal, {
      material: "steel",
      mass_g: 8,
      color: "#94a3b8",
      ...casePose,
      explode_dir: [0, 0, 0.5],
    })
    .payload("pixel8_pro", phoneLocal, {
      material: "aluminum",
      mass_g: 213,
      color: "#64748b",
      ...casePose,
      explode_dir: [0, -0.5, 1.0],
    })
    .joint({
      name: "phone_fit",
      kind: "fixed",
      parent: "case_body",
      child: "pixel8_pro",
      anchor: [0, caseCenterY * Math.cos(tiltRad), caseCenterY * Math.sin(tiltRad)],
      axis: [0, 0, 1],
    })
    .joint({
      name: "magsafe_glue",
      kind: "fixed",
      parent: "case_body",
      child: "magsafe_ring",
      anchor: [magCenterX, magCenterY * Math.cos(tiltRad), magCenterY * Math.sin(tiltRad)],
      axis: [0, 0, 1],
    })
    // Full-range foldable hinge: folds completely flush into the back channel (0%) and opens to
    // the deployed desk stop (100%). Subtle friction torque (0.06 N*m) holds it open under taps
    // when Motors are On / during balance sweeps, while letting you fold it freely by hand with Motors Off!
    .joint({
      name: "kickstand_hinge",
      kind: "revolute",
      parent: "case_body",
      child: "kickstand",
      anchor: [magCenterX, hingeWorldY, hingeWorldZ],
      axis: [1, 0, 0],
      limits: [closeLimitRad, openLimitRad],
      motor_velocity: 0.0,
      motor_max_force: 0.06,
    })
    // Balance & tipping stability sweep: push upper screen backward (+Y) across increasing forces
    .test("desk_balance_sweep", {
      duration_s: 2.0,
      gravity: true,
      ground_plane: true,
      ground_z_mm: 0.0,
      ground_friction: 0.70,
      check_interference: false,
      pushes: [
        {
          target: "pixel8_pro",
          point: [0, outerW * 0.75 * Math.cos(tiltRad), outerW * 0.75 * Math.sin(tiltRad)],
          dir: [0, 1, 0],
          force_n: 1.5,
          start_s: 0.4,
          duration_s: 0.4,
        },
      ],
      sweep_forces_n: [0.5, 1.0, 1.5, 2.0, 3.0, 5.0],
    })
    .stress("kickstand_hinge_load", {
      part: "kickstand",
      force_n: [0, 3.0, 5.2],
      point_mm: [magCenterX, footWorldY, 0.5],
      support: "auto",
      description: "6.0 N symmetric desk reaction at the kickstand crossbar (~2.5x phone+case weight)",
      ghost_parts: ["case_body"],
    })
    .stress("case_screen_press", {
      part: "case_body",
      force_n: [0, 4.0, -4.5],
      point_mm: [0, 45.0, 52.0],
      support: "auto",
      description: "6.0 N screen tap transmitted through the case body into the desk edge",
      ghost_parts: ["kickstand"],
    });
}

asm
  .bom("MagSafe N52 Magnet Ring", 1, {
    spec: "OD 55 mm x ID 45 mm x 0.8 mm adhesive array",
    notes: "Drops into interior back pocket centered 80 mm from phone bottom edge",
  })
  .bom("M1.6x10 Stainless Dowel Pin", 2, {
    spec: "DIN 7 / ISO 2338, Ø1.6 x 10 mm",
    notes: "Press-fit through left and right case hinge knuckles & kickstand ears",
  })
  .step("Inspect printed case shell face-down", {
    parts: ["case_body"],
    instruction: "Lay the PETG `case_body` flat on its screen rim with the back U-channel and hinge knuckles facing up.",
    view: { yaw_deg: 135, pitch_deg: 36 },
    part_motion: {
      case_body: {
        from_offset_mm: [0, 0, 28],
        to_offset_mm: [0, 0, 0],
        from_rot_deg: [-viewAngle, 0, 0],
        to_rot_deg: [-viewAngle, 0, 0],
      },
    },
  })
  .step("Angle kickstand into the U-channel & pin hinge", {
    parts: ["kickstand"],
    hardware: ["2x M1.6x10 Stainless Dowel Pin"],
    instruction: "Angle `kickstand` ~40° to clear the U-channel edges, lower the ears between the knuckles, align the bores, and press one M1.6x10 stainless pin into each side.",
    view: { yaw_deg: 140, pitch_deg: 22 },
    part_motion: {
      case_body: {
        from_rot_deg: [0, 0, 0],
        to_rot_deg: [0, 0, 0],
        opacity: 0.42,
      },
      kickstand: {
        from_offset_mm: [0, 44, 18],
        to_offset_mm: [0, 0, 0],
        from_rot_deg: [-42, 0, 0],
        to_rot_deg: [0, 0, 0],
        pivot_mm: [magCenterX, hingeWorldY, hingeWorldZ],
      },
    },
  })
  .step("Seat MagSafe ring & deploy desk stand", {
    parts: ["case_body", "kickstand"],
    hardware: ["1x MagSafe N52 Magnet Ring"],
    instruction: "Flip the case upright, press the 55 mm MagSafe N52 ring into the recessed interior pocket (80 mm from bottom), and snap in the Pixel 8 Pro.",
    view: "iso",
    part_motion: {
      case_body: {
        from_rot_deg: [-20, 0, 0],
        to_rot_deg: [0, 0, 0],
        opacity: 1.0,
      },
      kickstand: {
        from_rot_deg: [-55, 0, 0],
        to_rot_deg: [0, 0, 0],
        pivot_mm: [magCenterX, hingeWorldY, hingeWorldZ],
        opacity: 1.0,
      },
    },
  });
