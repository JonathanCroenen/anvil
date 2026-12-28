# Anvil CAD scripting reference

Scripts are plain JavaScript (ES2023, strict mode, no module imports, no network access, no
async; local STL/3MF meshes may be read via `importStl()`, `import3mf()`, and `import3mfParts()`
when file imports are enabled). A script reads its parameters with `param()`, builds solids, and
ends with one `assembly()` chain. `console.log()` lines (up to 20 lines, 2048 bytes per line) are
captured on success as `console` and also shown when the script fails.

## Conventions

- Lengths are millimeters, forces newtons, masses grams. **Z is up** and right-handed; the print
  bed is the XY plane.
- Script angles are **degrees**, counter-clockwise seen from the positive axis. Joint `limits`
  and `motor_velocity` use radians.
- Solids and profiles are immutable: every method returns a new value, so results can be reused.
- Boxes start at the origin corner. Round shapes are centered on the Z axis.
- `segs` is the number of segments of a full circle (3 to 512). Leave it out for a smooth,
  printable default.
- Invalid arguments, unknown option names and empty parts throw an error with the script line.

## Parameters

`param(name, default, { min, max, step, unit, description }?)` returns a number that users can
change in the UI. Changed values are clamped to `min..max`. Use `Math.round()` for counts, and 0/1
for flags.

## 2D profiles (XY plane)

- `rect(w, h, { centered }?)` spans `[0,0]..[w,h]`
- `roundedRect(w, h, r, segs?)` spans `[0,0]..[w,h]`
- `circle(r, segs?)` centered on the origin
- `regularPolygon(sides, r)` with corner radius `r` and the first corner on +X
- `polygon([[x, y], ...])` in either winding direction; make holes with `.subtract()`

Profile2D methods:

- `.union(...others)`, `.subtract(...others)`, `.intersect(...others)`, `.hull()`
- `.offset(delta, joinType?)` grows or, if negative, shrinks the outline. `joinType` is
  `"round"` (default), `"miter"`, `"square"` or `"bevel"`
- `.translate(x, y)`, `.rotate(deg)`, `.scale(sx, sy?)`
- `.extrude(height, nDivisions?, twistDeg?, scaleTop?)` makes a Solid on `z = 0..height`.
  `scaleTop` is a number or `[sx, sy]`; 0 makes a point
- `.extrude(height, { chamfer?, chamferTop?, chamferBottom?, fillet?, filletTop?, filletBottom?, segs?, divisions?, twistDeg?, scaleTop? })`
  also bevels the edges around the top and bottom faces; see below
- `.fillet(r, segs?)` rounds and `.chamfer(d)` cuts every corner of the outline, `d` being the
  distance from the corner along both edges. Corners with too short edges get a smaller one
- `.revolve(segs?, degrees?)` turns the `x > 0` half around the Z axis; profile Y becomes Z

### Chamfers and fillets

Chamfers and fillets are made on 2D profiles and extrusions; a Solid has no `.fillet()`. Both forms
treat outer corners, inner concave corners and holes alike:

- `.fillet(r)` and `.chamfer(d)` on a profile shape the **vertical** edges of its extrusion. Every
  corner that turns by more than 1° counts, also those of coarse circles, so treat the outline
  first and subtract round holes after
- The options of `.extrude()` shape the **horizontal** edges around its end faces. `chamfer` (45°
  setback) and `fillet` (radius) set both ends, and the `Top` and `Bottom` variants set or override
  one end. An end takes either a chamfer or a fillet, and both ends together must stay below
  `height`. They cannot be combined with `twistDeg` or `scaleTop`
- Walls thinner than twice the bevel end in a ridge, which can be lower than `height`

```text
const outline = polygon([[0, 0], [40, 0], [40, 10], [10, 10], [10, 30], [0, 30]]).fillet(3);
const bracket = outline.subtract(circle(2).translate(33, 5))
  .extrude(6, { filletTop: 1.5, chamferBottom: 0.5 });
```

## 3D primitives

- `box(x, y, z, { centered }?)` spans `[0,0,0]..[x,y,z]`
- `cube(size, { centered }?)`
- `roundedBox(x, y, z, r, segs?, { centered }?)` has rounded vertical edges
- `chamferedBox(x, y, z, chamfer, { centered }?)` has 45° chamfers on the top and bottom edges
- `cylinder(r, h, segs?, { centered }?)` and `cone(rBottom, rTop, h, segs?)` stand on `z = 0`
- `sphere(r, segs?)` and `torus(majorR, minorR, majorSegs?, minorSegs?)` are centered on the origin
- `hexNut(flatToFlat, height)` is a hexagonal prism on `z = 0..height` with flats facing ±Y.
  Subtract it for a nut trap and add 0.2 to 0.4 mm to `flatToFlat` for fit
- `countersunkHole(shaftR, headR, headH, totalH)` is a screw cutter on `z = 0..totalH` with the
  head at the top. Subtract it with its top at the surface

`{ centered: true }` centers the shape on the origin in X, Y and Z.

## Gears

`spurGear({ teeth, module, thickness, bore?, pressure_angle?, clearance?, helix_deg?, backlash? })`

- An involute gear on `z = 0..thickness`, centered on Z, with a tooth pointing along +X.
- Pitch radius is `module * teeth / 2`. Meshing gears need the same `module` and
  `pressure_angle` (default 20), and a center distance equal to the sum of their pitch radii.
- `bore` is the shaft hole **diameter** (default 0).
- `clearance` (default 0.2) is the gap in mm left at each tooth flank when both gears use the
  same value. `backlash` (default 0) thins the teeth further.
- `helix_deg` makes a helical gear. Meshing helical gears need opposite signs.
- To mesh a second gear placed at +X of the first, rotate it about Z by
  `teethB % 2 === 0 ? 180 / teethB : 0` degrees before translating it.

`rack({ teeth, module, thickness, base_height?, pressure_angle?, clearance? })`

- A straight rack along +X on `z = 0..thickness` with teeth pointing to +Y. The pitch line is
  `y = 0`, the tooth pitch is `Math.PI * module`, and gaps are centered on multiples of the pitch.
- A gear meshes when its center is one pitch radius above the pitch line, at a gap, with a tooth
  pointing down (`.rotate(0, 0, -90)`).
- `base_height` (default `2 * module`) is the height of the bar below the teeth.

Gears and racks carry an exact `compound_convex` collider with one convex piece per tooth. It
follows every transform, and is preserved across unions with convex solids (such as a knob, hub, or
rack backing bar) or other `compound_convex` solids (up to 4096 hulls), as well as subtractions
that stay strictly inside a gear's hub (within its root radius, such as a center bore, D-shaft, or
hex nut trap) or below a rack's tooth roots (mounting holes in the rack base bar). Non-convex
unions or subtractions touching the teeth fall back to `auto_vhacd`. The hub collider ignores
interior bores, so make shaft holes with `bore` or hub-only `.sub()` cuts. `.intersect(other)`
preserves `convex_hull` when both operands are convex and drops gear metadata.

## Solid methods

- `.union(...others)` or `.add()`, `.subtract(...others)` or `.sub()`, `.intersect(other)`
- `.translate(x, y, z)`
- `.rotate(rxDeg, ryDeg, rzDeg)` turns about the world X axis, then Y, then Z, through the origin
- `.scale(s)` or `.scale(sx, sy, sz?)`, with factors greater than 0
- `.mirror(nx, ny, nz)` reflects across the plane through the origin with that normal
- `.hull()`
- `.center()`, `.centerXY()`, `.placeOnZ(z?)` move the bounding box; `placeOnZ` puts its lowest
  point at `z` (default 0)
- `.bounds()` returns `{ min, max, size, center }`, each `[x, y, z]`
- `.volume()` in mm³

`union(...solids)` and `hull(...solids)` combine many solids at once, also from an array. One
`union(list)` call is much faster than a chain. Let cutters stick out of the surface by about
0.1 mm so that no thin skin is left.

## Mesh imports

- `importStl(path, opts?)` loads a binary or ASCII STL file (up to 25 MiB, `~/` home expansion
  supported), welds coincident vertices on a grid, and returns a watertight `Solid`. Optional
  `opts`: `{ scale?, weld_tol_mm? }` (`scale > 0`, default `1.0`, e.g. `25.4` for inch STLs;
  `weld_tol_mm` in `1e-7..=1.0`, default `1e-5`). Throws if the mesh is empty, non-manifold, or
  file imports are disabled in the sandbox
- `import3mf(path, opts?)` loads a 3MF archive (up to 25 MiB, `~/` home expansion supported),
  applies any 3×4 `<item transform="...">` matrices, unit scaling, and optional
  `{ scale?, weld_tol_mm? }`, unions all build objects, and returns a watertight `Solid`
- `import3mfParts(path, opts?)` loads a 3MF archive with optional `{ scale?, weld_tol_mm? }` and
  returns an array of `{ name, solid }` objects — one per build item / model object, keeping
  object names (deduplicated with `_2`, `_3`, ...) and transforms separate

Imported solids support every `Solid` method (`.translate()`, `.rotate()`, `.subtract()`,
`.bounds()`, etc.).

## Staging props (`props`)

The read-only `props` global object provides realistic reference solids for payloads, clearances,
and in-use staging. Every prop is centered on XY and rests on `z = 0`, and returns an immutable
`Solid`:

- `props.phone()` — smartphone rounded slab (`75 × 8.5 × 155 mm`; typical payload `mass_g: 200`)
- `props.tablet()` — tablet rounded slab (`180 × 7 × 250 mm`; typical payload `mass_g: 480`)
- `props.sodaCan()` — 355 ml beverage can (`Ø66 × 122 mm` with tapered neck; typical payload
  `mass_g: 380` full)
- `props.aaBattery()` — AA cell (`Ø14.5 × 50.5 mm` with positive button; typical payload
  `mass_g: 23`)
- `props.bearing608()` — 608 skateboard/3D-printer bearing (`OD 22 mm, ID 8 mm, height 7 mm`;
  typical payload `mass_g: 12`)
- `props.m3Bolt(length_mm?)` — M3 socket head cap screw (default `length_mm` is `12`; head
  `Ø5.5 × 3 mm` atop shank `Ø3 × length_mm`; typical payload `mass_g: 1.5`)
- `props.creditCard()` — ISO/IEC 7810 ID-1 card (`85.6 × 53.98 × 0.76 mm` with 3.18 mm rounded
  corners; typical payload `mass_g: 5`)

## Assembly

`assembly(name?)` starts the assembly and is called once. Its methods can be chained.

`.part(name, solid, opts?)` adds a printed part. `.payload(name, solid, opts?)` adds an object that
is simulated but not printed, such as a phone. Options:

- `material`: a preset name (`"PLA"` default, `"PETG"`, `"ABS"`, `"ASA"`, `"TPU"`, `"rubber"`,
  `"silicone"`, `"aluminum"`, `"steel"`) OR a custom material object
  `{ base?, name?, density_g_cm3?, friction?, restitution?, youngs_modulus_mpa?, yield_strength_mpa?, layer_yield_ratio? }`
  (`base` inherits preset defaults; `layer_yield_ratio` is in `(0, 1]`, e.g. `1.0` for isotropic
  metals or `0.4` for carbon-filled nylon)
- `infill`: 0 to 1 (default 0.2). Printed parts use an effective density of
  `density * (0.35 + 0.65 * infill)` (modeling solid shells plus partial infill). Payloads are
  always solid (`density`)
- `mass_g`: replaces the mass computed from volume, material and infill
- `color`: `"#rrggbb"` or `[r, g, b, a]` with values from 0 to 1
- `fixed`: `true` keeps the part in place in every simulation. To pin a part for a single test, use
  `fixed_parts` on `.test()`
- `at: [x, y, z]` and `rot: [rx, ry, rz]`: initial pose. Same as `.rotate(...rot).translate(...at)`
- `explode_dir: [x, y, z]`: direction and distance in exploded views. Its length is relative to
  the assembly diagonal, **not millimeters**: at full explode (`explode_factor` 1) a
  vector of length 1 moves the part by half the diagonal. Typical lengths are 0.3 to 1.0, e.g.
  `[0, 0, 0.6]`; a value like `[0, 0, 40]` throws the part far out of view
- `print_up: [x, y, z]`: optional unit vector (in the solid's local frame, rotated automatically
  by `rot` when `rot` is used) pointing along this part's FDM print-bed +Z axis (defaults to
  world `[0, 0, 1]`). Honored by print layout and export (`export_model`, CLI
  `export --layout print`, Print mode, and `analyze_printability` when `auto_orient: true`) as well
  as structural stress layer-delamination checks so printing and stress analysis always agree on
  the part's print layers
- `collider`: `"auto"` (default; exact where known, otherwise a convex decomposition), `"convex"`,
  `"compound"`, `"trimesh"`, or a custom physics collider passed as a convex/compound `Solid` or an
  array of convex `Solid`s (`[piece1, piece2, ...]`) in the same local coordinates as the part.
  Custom collider solids keep the part's full visual/export mesh while simulating collisions with
  the exact convex pieces (useful for dynamic concave or filleted parts like notched stands or
  brackets). `union()` of convex solids also preserves an exact `compound_convex` collider
  automatically (up to 4096 pieces)

`.joint({ name, kind, parent, child, anchor, axis, limits?, motor_velocity?, motor_max_force?, gear_ratio?, contacts?, stiffness?, damping?, rest_pos?, friction? })`

- `kind`: `"fixed"`, `"revolute"`, `"prismatic"`, `"spherical"`, `"gear"` or `"rack_and_pinion"`
- `parent` and `child` are part names. `parent` may be `"ground"`
- `anchor` (mm) and `axis` are in world coordinates at the initial pose. `anchor` is required for
  revolute, prismatic and spherical joints, `axis` for revolute and prismatic joints
- `limits: [min, max]` and `motor_velocity` use rad and rad/s, or mm and mm/s for prismatic joints
- `motor_max_force` is N·m, or N for prismatic joints
- `stiffness`, `damping`, `rest_pos`, `friction`: optional passive joint mechanics for `"revolute"`
  and `"prismatic"` joints (cannot be combined with `motor_velocity` on the same joint). Units:
  `N·m/rad`, `N·m·s/rad`, `rad`, `N·m` for `"revolute"`; `N/mm`, `N·s/mm`, `mm`, `N` for
  `"prismatic"`. `rest_pos` (relative to the initial pose) requires `stiffness > 0`. Passive
  springs and friction stay active when a test or scene sets `motors: false`
- `gear_ratio` for `"gear"` is child speed / parent speed, negative for external gears. It
  defaults to `-parentTeeth / childTeeth` for two `spurGear()` parts. For `"rack_and_pinion"` it
  is required: rack mm/s per pinion rad/s, which is the signed pitch radius
- `contacts`: optional boolean (default `false`), allowed on `"revolute"`, `"prismatic"`, and
  `"spherical"` joints. Set `contacts: true` when `parent` and `child` should physically collide
  (e.g. a hinged lid or kickstand stopping against a physical backstop on its parent, or a
  `"ground"`-jointed part contacting the ground plane)
- `"gear"` and `"rack_and_pinion"` couple motion kinematically in `"hybrid"` and
  `"kinematic_coupled"` modes; in `"full_contact"` mode, gear and rack-and-pinion couplings are
  driven by actual tooth collision rather than kinematic ratios. Give both parts their own revolute
  or prismatic joint as well

`.test(name, opts?)` adds a physics test. Options:

- `duration_s` (2.5), `dt_s` (1/240), `gravity` (`true` for `[0, 0, -9.81]`, `false` for zero-G,
  or a custom `[gx, gy, gz]` vector in `m/s²`)
- `ground_plane` (true), `ground_z_mm` (lowest printed part), `ground_friction` (0.6)
- `pushes: [{ target, dir, force_n, point?, start_s?, duration_s? }]`: forces on a part along
  `dir`, at `point` in world mm or else the center of mass. `start_s` is 0 and `duration_s` is 0.5
- `sweep_forces_n: [1, 2, 5]`: force sweep. Repeats the test with the first push at each of these
  forces, and evaluates every run against the test's own `expect`, `check` and interference checks.
  Without `pushes` it pushes a free-standing part. Each force gets its own entry in `force_sweep`
  and never changes the `status` of the test itself
- `check_interference` (true), `min_clearance_mm` (0.2)
- `allow_overlap: [{ a, b, max_mm }, ...]` (none): per-pair overlap tolerances overriding the
  default jamming threshold for specific press-fits, snap-fits, or compliant stops without
  disabling interference checking for the rest of the assembly
- `clearance_samples`: target total number of clearance snapshots across the run (`2..=2000`,
  default 42 including start and end)
- `contact_mode`: `"hybrid"` (default), `"kinematic_coupled"` or `"full_contact"`. In
  `"hybrid"`, `gear` and `rack_and_pinion` couplings are driven kinematically while non-coupled
  parts still collide. In `"kinematic_coupled"`, inter-part contact impulses among jointed and
  fixed-vs-jointed mechanism parts are also disabled for jitter-free kinematic previews (free
  bodies, payloads, and explicit `contacts: true` joints still collide). In `"full_contact"` mode, `gear` and `rack_and_pinion`
  couplings are driven by actual tooth collision rather than kinematic ratios (keep
  `compound_convex` colliders on meshing gears/racks)
- `fixed_parts: ["base", ...]` (none): names of parts pinned in space for this test only. They stay
  free in every other test
- `motors`: `false` disables the non-zero drive motors for this test, while the real joints, their
  limits and their friction detents stay active. Leave it out to run joints as declared
- `params: { name: value, ... }`: optional parameter overrides applied automatically when running
  this test (e.g. staging a folding stand in its open pose without changing the script's defaults)
- `expect: [{ part, min_travel_mm?, max_travel_mm?, min_rotation_deg?, max_rotation_deg?, max_tilt_deg? }]`:
  motion assertions checked against each named part (bounds must be non-negative, at least one
  bound is required, and `min <= max`). Any failed assertion fails the test, e.g.
  `expect: [{ part: "gear_driven", min_rotation_deg: 45 }]`. The travel bounds apply to
  `max_displacement_mm`, the peak straight-line distance of the center of mass from its start. The
  rotation bounds apply to `total_rotation_deg`, the cumulative rotation, so back-and-forth wobble
  adds up. `max_tilt_deg` limits the peak tilt from the starting orientation at any moment of the
  run, which suits "stays upright" checks
- `check: (res, params) => ...`: custom pass/fail function for anything `expect` cannot say, see
  [Test results and `check`](#test-results-and-check)

Keep mechanisms physically real in physics tests, so that the solver tests the actual hinge and
stops under gravity:

- Never replace a moving `"revolute"` or `"prismatic"` joint with `kind: "fixed"` just to pass a
  stability test. That hides a hinge that would fold or a stop that would not hold. Keep the real
  joint with its `limits`, and set `motors: false` in the tests where nothing should drive it.
- Do not set `fixed: true` on a free-standing object just for one swing test. It pins the part in
  every test, so tipping and stability tests pass without testing anything. List the part in that
  test's `fixed_parts` instead.
- Use `.test()` for automated verification checks (pushes, force sweeps, `expect` and `check`
  assertions) and `.scene()` to curate interactive Physics mode playgrounds for the user.

```text
.joint({ name: "hinge", kind: "revolute", parent: "base", child: "lid", anchor: [0, 20, 10],
         axis: [1, 0, 0], limits: [0, 1.9], motor_velocity: 1.5, motor_max_force: 0.2 })
.test("lid_swings", { fixed_parts: ["base"], expect: [{ part: "lid", min_rotation_deg: 60 }] })
.test("stands_open", { motors: false, expect: [{ part: "base", max_tilt_deg: 2 }] })
```

### Test results and `check`

Every test ends with a `status`:

- `"failed"`: the solver diverged, parts jammed into each other (`check_interference`), an `expect`
  bound was missed, or `check` failed or threw. The reasons are listed in `failures`
- `"passed"`: nothing failed, and the test has an `expect` bound or a `check`
- `"completed"`: nothing failed, but the test asserts nothing, so it is **not** a verification of
  the design. Read the motion of the parts, or add `expect` or `check`

Motion alone never fails a test: a part that tips, rolls or falls only fails it through `expect` or
`check`.

`check(res, params)` runs after the simulation and decides from the measured motion. It is skipped
when the solver diverged, and cannot override a jam or a missed `expect` bound.

```text
.test("brush_rolls_in_cradle", {
  duration_s: 2,
  check(res, params) {
    const { stand, brush } = res.parts;
    if (stand.max_tilt_deg > params.max_stand_tilt) return `stand tilted ${stand.max_tilt_deg.toFixed(1)} deg`;
    const drop = brush.start_com_mm[2] - brush.min_com_z_mm;
    return drop < 3 || `brush dropped ${drop.toFixed(1)} mm`;
  },
})
```

- Write it as an arrow function, `function`, or method shorthand, or as a string containing the source
  of one (e.g. `"(res, params) => ..."` or `"check(res, params) { ... }"`). It cannot be `async`, a
  generator, or a `class`
- It runs in an isolated sandbox with a 1 s limit. Variables and functions of the script, `param()`
  and the CAD functions do **not** exist there: define helpers inside the function, and read
  parameter values from `params` (`params.width` for `param("width", ...)`). `console.log()` does
  nothing
- Return `true`, `[]`, or `{ passed: true }` to pass. Return `false`, a non-empty reason string, an
  array of reasons, or `{ passed: false, message?, messages? }` to fail with those reasons (unknown
  object keys are rejected). Returning nothing, `null`, a number or an empty string is an error and
  fails the test
- Reading a property or array index that does not exist anywhere inside `res` or `params` (including
  nested poses, vectors like `final_com_mm`, and `interference_events`) throws and lists the valid
  names or index range. Test for an optional property with `"name" in res.parts`

`res` holds:

- `test_name`, `duration_s`, `contact_mode`, `warnings`
- `sweep_force_n`: the force of the current `sweep_forces_n` run, `null` in the main run
- `parts`: an object keyed by part name (`res.parts.stand`, `res.parts["left arm"]`). The
  `run_simulation` tool returns the same entries as an array named `part_summaries`
- `interference_events: [{ time_s, part_a, part_b, signed_distance_mm }]`: a negative distance is the
  overlap depth, a positive one a gap below `min_clearance_mm`
- `min_observed_clearance_mm`: smallest gap seen between parts that are not joined, or `null` when
  `check_interference` is off or no such pair was sampled. `null < 0.2` is `true` in JavaScript,
  so test for `null` first
- `pair_clearances: [{ part_a, part_b, start_distance_mm, min_distance_mm, max_overlap_growth_mm, min_time_s, contact_enabled }]`:
  per-pair closest-approach summary across sampled snapshots, sorted by `min_distance_mm`
- `clearance_snapshots`: actual number of clearance snapshots evaluated (`0` when
  `check_interference` is `false`)
- `resolved: { colliders, ignored_contact_pairs, default_motor_limits, sweep_push, ground_z_mm, gravity_mps2 }`:
  actual physics setup used by the solver — built collider kind per part, disabled contact pairs,
  joints using default motor force limits, resolved `force_sweep` push, ground Z height in mm, and
  resolved world gravity vector `[gx, gy, gz]` in `m/s²`

Each part has the fields below. "World" is in the axes of the assembly. "Local" is in the axes the
part had at the start, as set by its `rot` option; without `rot` both are the same, also when the
solid itself was turned with `.rotate()`.

- `name`
- `start_pose`, `final_pose`: `{ position, rotation }` of the part's **origin**, in mm and as unit
  quaternion `[x, y, z, w]`. All other positions are of the center of mass
- `start_com_mm`, `final_com_mm`: center of mass `[x, y, z]` in the world
- `delta_position_world_mm`, `delta_position_local_mm`: net move of the center of mass
- `max_displacement_mm`: peak distance of the center of mass from its start
- `min_com_z_mm`, `max_com_z_mm`: lowest and highest center of mass. The peak drop is
  `start_com_mm[2] - min_com_z_mm`
- `max_tilt_deg`: peak angle between the part's initially vertical direction and world +Z. Turning
  about Z does not count as tilt, rolling about a horizontal axis does
- `total_rotation_deg`: cumulative rotation, above 360 for parts that spin
- `net_rotation_deg`: angle between the start and final orientation, 0 to 180
- `net_rotation_axis_world`, `net_rotation_axis_local`: unit axis of that net rotation, which is
  positive about it; `[0, 0, 0]` when the part did not turn
- `delta_rotation_world_deg`, `delta_rotation_local_deg`: the net rotation as `[rx, ry, rz]`, in the
  order of `.rotate()`. These angles wrap at ±180° and the middle one stays within ±90°, so use them
  for small or single-axis turns only. For larger turns use `net_rotation_deg` with its axis, and
  for full revolutions `total_rotation_deg`
- `final_linvel_mm_s`, `final_angvel_deg_s`: final velocities `[x, y, z]` in the world, near 0 for a
  part that came to rest

`.scene(name, opts?)` declares a curated interactive playground shown as a one-click pill in
Physics mode (separate from automated `.test()` verification checks) and returns the assembly for
chaining. Options:

- `description`: short human-readable hint explaining what to grab, poke, or watch
- `gravity` (`true`, `false`, or `[gx, gy, gz]` in `m/s²`), `ground_plane` (true), `ground_z_mm`, `ground_friction` (0.6)
- `contact_mode`: `"hybrid"` (default), `"kinematic_coupled"`, or `"full_contact"`
- `fixed_parts: ["frame", ...]`: parts held stationary for this scene (e.g. holding a phone case
  or gearbox frame steady so the user can grab a kickstand or crank by hand)
- `motors`: `true` to engage drive motors automatically (e.g. a motorized kinematic gearbox demo),
  or `false` (default) for freehand grabbing and cranking
- `params: { name: value, ... }`: optional parameter overrides staged cleanly for this scene
- `view`: optional camera framing (`"iso"`, `"front"`, `"bottom"`, `{ yaw_deg, pitch_deg }`, or
  `{ eye, target }`); see [Camera views](#camera-views)

Author complementary `.scene()` presets whenever a design has multiple ways a user wants to play
with it — for example, `"Motorized Kinematics"` (`contact_mode: "kinematic_coupled"`, `motors: true`)
alongside `"Hand Crank"` (`contact_mode: "full_contact"`, `motors: false`) for a gearbox, or
`"Fold Kickstand"` (`fixed_parts: ["case_body"]`, `gravity: false`, `ground_plane: false`) alongside
`"Standing on Desk"` (`params: { pose_mode: 1 }`, `gravity: true`, `ground_plane: true`) for a phone
case.

`.bom(name, qty, { spec?, notes? }?)` adds an off-the-shelf hardware item to the assembly bill of
materials and returns the assembly for chaining. `name` must be non-empty and `qty` must be a
positive integer (`>= 1`).

`.step(title, { parts, instruction, hardware?, slide_dir?, slide_mm?, rot_start_deg?, view?, part_motion? })`
adds one choreographed step to the assembly build guide and returns the assembly for chaining.
`title` and `instruction` must be non-empty, `parts` names the parts installed in this step,
optional `hardware` lists hardware items, optional `slide_dir: [x, y, z]` + `slide_mm` set the
slide-in path, optional `rot_start_deg: [rx, ry, rz]` smoothly rotates active parts into alignment
as they slide in, optional `view` (`"iso"`, `"back"`, `{ yaw_deg, pitch_deg }`, or `{ eye, target }`)
rotates the camera to the best viewing angle for the step, and optional
`part_motion: { [part]: { from_offset_mm?, to_offset_mm?, from_rot_deg?, to_rot_deg?, pivot_mm?, opacity? } }`
choreographs relative rotations/positions of multiple parts (e.g. angling a hinge into a slot or
laying a housing flat to expose the back).

`.stress(name, { part, force_n, point_mm?, support?, layer_normal?, resolution?, min_safety_factor?, description?, ghost_parts?, hide_parts?, params? })`
declares a curated structural stress load case for the Stress view and MCP `analyze_stress({ stress_name })`
and returns the assembly for chaining. `force_n` is a non-zero `[fx, fy, fz]` vector in Newtons,
optional `point_mm` overrides the load point in world mm, `support` defaults to `"auto"`
(`"bed_contact"`, `"min_x"`, `"max_x"`, `"min_y"`, `"max_y"`, `"min_z"`, `"max_z"`), optional
`layer_normal: [x, y, z]` overrides the part's `print_up` FDM layer-stack normal in world
coordinates, optional `min_safety_factor` (`> 0`) sets the target safety factor for advisories
and verdict badges (defaults to `1.5`), optional `ghost_parts` / `hide_parts` make surrounding
parts translucent or hidden so internal stress hotspots stay visible, and optional
`params: { name: value }` stages the assembly in the loaded pose automatically when this stress
case is evaluated. `resolution` trades speed for detail: `"fast"` (quick coarse check),
`"standard"` (default) or `"fine"` (dense cross-sections and a fine heatmap mesh).

### Camera views

`view: { yaw_deg, pitch_deg }` says where the camera **eye** is, looking at the model:

- `yaw_deg` is the azimuth of the eye around +Z, counter-clockwise from +X: `0` = right (+X),
  `90` = back (+Y), `180` = left (-X), `-90` = front (-Y), `-45` = iso (front right)
- `pitch_deg` is the elevation of the eye above the XY plane: `90` = top looking down, `0` =
  horizon, `-90` = bottom looking up, `35.3` = iso

For example, `{ yaw_deg: 135, pitch_deg: 25 }` looks from the back left, slightly above.

## Example

```js
const w = param("width", 40, { min: 20, max: 80, step: 1, unit: "mm" });

const plate = roundedBox(w, 30, 4, 3).centerXY();
const hole = countersunkHole(1.7, 3.2, 1.8, 4.2).translate(0, 0, -0.1);
const post = cylinder(4, 20).translate(0, 8, 3.9);

assembly("bracket")
  .part("bracket", plate.subtract(hole).union(post), { material: "PETG", infill: 0.3 })
  .test("stands", {
    duration_s: 1.0,
    expect: [{ part: "bracket", max_travel_mm: 2.0, max_rotation_deg: 5.0 }],
  });
```
