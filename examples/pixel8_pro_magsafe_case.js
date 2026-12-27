// Google Pixel 8 Pro — MagSafe + Flush U-Frame Kickstand 3D-Printable Case
// Real Pixel 8 Pro dimensions: 162.6 x 76.5 x 8.8 mm (213 g), camera visor +3.2 mm,
// MagSafe ring (OD 55 mm, ID 45 mm) centered 80 mm from bottom edge.
//
// Mechanical hinge design:
//   - Drop-in captive pin saddles open from the phone cavity (+Z) so two M1.6x12 stainless dowel
//     pins slide through the kickstand ears in the open and drop straight down into the case
//     bearings before snapping in the Pixel 8 Pro (0% overhang, zero external side holes).
//   - Integrated angled hard-stop walls carved into the solid 4.2 mm case backplate directly above
//     each hinge ear physically stop the flat backs of both kickstand arms at `viewing_angle_deg`
//     (upward-facing +Z normal -> 0% overhang when printed flat).
//   - Support-free 40° beveled inner stop ledge at the foot crossbar stops the kickstand flush at
//     Z = 0 when folded closed (0%) without pushing into the phone cavity.
//
// Coordinates in local (flat print) frame:
//   X: phone length (-L/2 .. +L/2), USB-C at -X, camera visor at +X
//   Y: phone width  (0 .. outerW), bottom long edge (standing edge) at Y = 0
//   Z: thickness    (0 = outer back face resting on print bed, +Z = screen side)

const wall          = param("wall_mm", 2.0, { min: 1.4, max: 3.2, step: 0.2, unit: "mm", description: "Side perimeter wall thickness" });
const backThick     = param("back_thickness_mm", 4.2, { min: 3.6, max: 5.2, step: 0.2, unit: "mm", description: "Back plate thickness (recesses 3.2 mm camera visor, MagSafe pocket & flush kickstand)" });
const fitGap        = param("fit_clearance_mm", 0.35, { min: 0.20, max: 0.60, step: 0.05, unit: "mm", description: "Radial fit clearance around Pixel 8 Pro" });
const hingeGap      = param("hinge_clearance_mm", 0.30, { min: 0.20, max: 0.50, step: 0.05, unit: "mm", description: "FDM clearance between kickstand ears and case hinge knuckles" });
const viewAngle     = param("viewing_angle_deg", 48, { min: 42, max: 58, step: 1, unit: "deg", description: "Landscape screen viewing angle from desk (sets the physical hinge hard-stop angle)" });
const kickstandOpen = param("kickstand_open_pct", 100, { min: 0, max: 100, step: 5, unit: "%", description: "0% = folded completely flush into case back, 100% = seated against deployed hard-stop" });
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
const pinLen = 12.0; // M1.6x12 stainless dowel pins: 2.2 mm bearing engagement in each flanking knuckle
const pinBoreR = pinDia / 2 + 0.10; // Ø1.8 mm smooth running fit
const earR = legThick / 2;
const hingeZ = earR;

// Compute exact desk deployment spread angle upfront so the physical hard-stop wall matches `viewAngle`
const tiltRad = (viewAngle * Math.PI) / 180;
const hingeWorldY = hingeY * Math.cos(tiltRad) - hingeZ * Math.sin(tiltRad);
const hingeWorldZ = hingeY * Math.sin(tiltRad) + hingeZ * Math.cos(tiltRad);
const sinAlpha = Math.min(0.95, (hingeWorldZ - 0.20) / legLen);
const alphaDeg = (Math.asin(sinAlpha) * 180) / Math.PI;
const fullDeployRotDeg = 180.0 - alphaDeg;
const fullSpreadDeg = fullDeployRotDeg - viewAngle;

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

// U-shaped through-channel for the flush kickstand, shaped at the top of each arm to form an
// exact angled mechanical hard-stop wall at `fullSpreadDeg` (plane normal points upward in +Z,
// so the stop wall prints cleanly with 0% overhang!).
const slotGap = hingeGap;
const stopClearance = 0.25;
const stopPlaneDist = earR + stopClearance;
const slotW = armW + 2 * slotGap;

// Build one arm track cutout whose upper wall is the exact angled hard-stop plane at `fullSpreadDeg`.
const makeArmTrackCut = (armX) => {
  // Lower leg channel up to `hingeY` (strictly below the angled hard-stop plane)
  const legTrack = box(slotW, legLen + slotGap, backThick + 2.0, { centered: true })
    .translate(armX, (footY - slotGap + hingeY) / 2, backThick / 2);
  // Circular ear clearance bore around the hinge axis
  const earClear = cylinder(stopPlaneDist, slotW, 32)
    .rotate(0, 90, 0)
    .translate(armX - slotW / 2, hingeY, hingeZ);
  // Swept stop-face pocket: its +Y wall lies strictly on `u*sin(S) - v*cos(S) = stopPlaneDist`,
  // stopping the flat outer back of the kickstand arm squarely at `fullSpreadDeg` while staying
  // upward-facing (+Z) for zero-overhang flat printing.
  const stopPocketBox = box(slotW, 12.0, 12.0, { centered: true })
    .translate(0, stopPlaneDist - 6.0, 0)
    .rotate(fullSpreadDeg - 90.0, 0, 0)
    .translate(armX, hingeY, hingeZ);
  const upperBand = box(slotW, 12.0, backThick + 2.0, { centered: true })
    .translate(armX, hingeY + 1.0, backThick / 2);
  return union(legTrack, earClear, stopPocketBox.intersect(upperBand));
};

// Crossbar through-slot with a 40° beveled inner closed-stop ledge along the bottom edge (Y = footY)
// so the kickstand stops flush at Z = 0 when folded closed and cannot push into the phone cavity.
const crossSlotW = rightArmX - leftArmX + armW + 2 * slotGap;
const crossTrackLower = box(crossSlotW, crossbarH + 2 * slotGap, backThick + 2.0, { centered: true })
  .translate(magCenterX, footY + crossbarH / 2, backThick / 2);
// 40-degree support-free closed-stop wedge added back on the +Z inner edge at Y = footY
const stopLedgeH = 1.0;
const stopLedgeDepth = 0.84; // tan(40°) * 1.0 mm -> 40° from vertical, zero overhang
const closedStopLedge = hull(
  box(crossSlotW + 1.0, 0.05, 0.05, { centered: true })
    .translate(magCenterX, footY - slotGap, backThick - stopLedgeH),
  box(crossSlotW + 1.0, stopLedgeDepth, 0.05, { centered: true })
    .translate(magCenterX, footY - slotGap + stopLedgeDepth / 2, backThick),
);

const kickstandSlot = union(
  makeArmTrackCut(leftArmX),
  makeArmTrackCut(rightArmX),
  crossTrackLower.sub(closedStopLedge),
);

// Top-loading (+Z phone-cavity side) drop-in pin saddles flanking each kickstand arm:
// Each M1.6x12 dowel pin threads through the kickstand ear in the open and drops straight down
// from the inside (+Z) into these semi-circular bearings, then is captured by the phone back!
const pinSlotSpan = pinLen + 0.4; // 12.4 mm span -> 0.2 mm axial clearance each end
const makeDropInPinSaddle = (armX) => {
  const seat = cylinder(pinBoreR, pinSlotSpan, 24)
    .rotate(0, 90, 0)
    .translate(armX - pinSlotSpan / 2, hingeY, hingeZ);
  // Open vertical drop-in channel extending straight up into the phone cavity (+Z)
  const dropChannel = box(pinSlotSpan, 2 * pinBoreR, backThick - hingeZ + 1.0, { centered: true })
    .translate(armX, hingeY, hingeZ + (backThick - hingeZ + 1.0) / 2);
  // Gentle 45° lead-in funnel at the cavity floor so pins drop in effortlessly
  const funnel = hull(
    box(pinSlotSpan, 2 * pinBoreR, 0.05, { centered: true })
      .translate(armX, hingeY, backThick - 0.5),
    box(pinSlotSpan, 2 * pinBoreR + 1.0, 0.05, { centered: true })
      .translate(armX, hingeY, backThick + 0.1),
  );
  return union(seat, dropChannel, funnel);
};

const leftPinSaddle = makeDropInPinSaddle(leftArmX);
const rightPinSaddle = makeDropInPinSaddle(rightArmX);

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
  .sub(leftPinSaddle)
  .sub(rightPinSaddle);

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

// Matching 40° relief bevel along the crossbar's inner foot edge to seat against the closed-stop ledge
const crossbarRelief = hull(
  box(crossSlotW + 2.0, 0.05, 0.05, { centered: true })
    .translate(magCenterX, footY - 0.1, legThick - 0.8),
  box(crossSlotW + 2.0, 1.0, 0.05, { centered: true })
    .translate(magCenterX, footY + 0.4, legThick + 0.2),
);

const leftEarPinBore = cylinder(pinBoreR, armW + 2.0, 24)
  .rotate(0, 90, 0)
  .translate(leftArmX - (armW + 2.0) / 2, hingeY, hingeZ);
const rightEarPinBore = cylinder(pinBoreR, armW + 2.0, 24)
  .rotate(0, 90, 0)
  .translate(rightArmX - (armW + 2.0) / 2, hingeY, hingeZ);

const kickstandLocal = union(leftArm, rightArm, crossbar, leftEar, rightEar)
  .sub(crossbarRelief)
  .sub(leftEarPinBore)
  .sub(rightEarPinBore);

// --- 3. Hardware & Reference Payloads (Pixel 8 Pro 213 g, MagSafe Ring 8 g, 2x M1.6x12 Steel Pins) ---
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

const pinLocal = (armX) =>
  cylinder(pinDia / 2, pinLen, 20)
    .rotate(0, 90, 0)
    .translate(armX - pinLen / 2, hingeY, hingeZ);
const hingePinsLocal = union(pinLocal(leftArmX), pinLocal(rightArmX));

// --- 4. Standing Desk Pose & Foldable Hinge Kinematics ---
const openFrac = kickstandOpen / 100.0;
const currentKickRotDeg = viewAngle + fullSpreadDeg * openFrac;
// Revolute joint limits match the physical hard-stop walls (0% flush to 100% deployed stop).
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
    .payload("hinge_pins", hingePinsLocal, {
      material: "steel",
      mass_g: 0.4,
      color: "#cbd5e1",
      ...casePose,
      explode_dir: [0, 0, 0.8],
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
    .joint({
      name: "pins_captured",
      kind: "fixed",
      parent: "case_body",
      child: "hinge_pins",
      anchor: [magCenterX, hingeWorldY, hingeWorldZ],
      axis: [1, 0, 0],
    })
    // Full-range foldable hinge: folds completely flush against the bottom closed-stop bevel (0%)
    // and opens until both kickstand arms seat squarely against the angled case hard-stops (100%).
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
      expect: [
        { part: "case_body", max_tilt_deg: 20 },
        { part: "pixel8_pro", max_tilt_deg: 20 },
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
    })
    .step("Lay printed case shell face-up (cavity open)", {
      parts: ["case_body"],
      instruction: "Place the PETG `case_body` flat on its back with the interior phone cavity facing up so the two open-top hinge pin saddles are exposed.",
      view: { yaw_deg: -35, pitch_deg: 52 },
      part_motion: {
        case_body: {
          from_offset_mm: [0, 0, 26],
          to_offset_mm: [0, 0, 0],
          from_rot_deg: [-viewAngle, 0, 0],
          to_rot_deg: [-viewAngle, 0, 0],
        },
      },
    })
    .step("Thread M1.6x12 pins through kickstand & drop into saddles", {
      parts: ["kickstand", "hinge_pins"],
      hardware: ["2x M1.6x12 Stainless Dowel Pin"],
      instruction: "Slide one M1.6x12 steel pin through each kickstand ear in the open (2.2 mm protruding on each side), then lower the kickstand + pins straight down from inside the phone cavity into the funnelled pin saddles.",
      view: { yaw_deg: -40, pitch_deg: 44 },
      part_motion: {
        case_body: {
          from_rot_deg: [-viewAngle, 0, 0],
          to_rot_deg: [-viewAngle, 0, 0],
          opacity: 0.45,
        },
        kickstand: {
          from_offset_mm: [0, 0, 36],
          to_offset_mm: [0, 0, 0],
          from_rot_deg: [-fullSpreadDeg - viewAngle, 0, 0],
          to_rot_deg: [-fullSpreadDeg - viewAngle, 0, 0],
          pivot_mm: [magCenterX, hingeWorldY, hingeWorldZ],
        },
        hinge_pins: {
          from_offset_mm: [0, 0, 36],
          to_offset_mm: [0, 0, 0],
          from_rot_deg: [-viewAngle, 0, 0],
          to_rot_deg: [-viewAngle, 0, 0],
        },
      },
    })
    .step("Seat MagSafe ring, snap in phone & deploy to hard-stop", {
      parts: ["case_body", "kickstand", "magsafe_ring"],
      hardware: ["1x MagSafe N52 Magnet Ring"],
      instruction: "Press the 55 mm MagSafe N52 ring into its recessed pocket, snap in the Pixel 8 Pro (which locks both hinge pins into their saddles), and swing the kickstand out until both arms seat firmly against the angled case hard-stops.",
      view: "iso",
      part_motion: {
        case_body: {
          from_rot_deg: [-20, 0, 0],
          to_rot_deg: [0, 0, 0],
          opacity: 1.0,
        },
        kickstand: {
          from_rot_deg: [-fullSpreadDeg, 0, 0],
          to_rot_deg: [0, 0, 0],
          pivot_mm: [magCenterX, hingeWorldY, hingeWorldZ],
          opacity: 1.0,
        },
        hinge_pins: {
          from_rot_deg: [-20, 0, 0],
          to_rot_deg: [0, 0, 0],
          opacity: 1.0,
        },
        magsafe_ring: {
          from_offset_mm: [0, -18, 28],
          to_offset_mm: [0, 0, 0],
          opacity: 1.0,
        },
      },
    });
}

asm
  .bom("MagSafe N52 Magnet Ring", 1, {
    spec: "OD 55 mm x ID 45 mm x 0.8 mm adhesive array",
    notes: "Drops into interior back pocket centered 80 mm from phone bottom edge",
  })
  .bom("M1.6x12 Stainless Dowel Pin", 2, {
    spec: "DIN 7 / ISO 2338, Ø1.6 x 12 mm",
    notes: "Slide through kickstand ears first, then drop straight down into the open +Z case saddles from inside the phone cavity",
  });
