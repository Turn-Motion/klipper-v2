# Turn-Motion Klipper fork: change ledger and update guide

This repository is upstream Klipper (https://github.com/Klipper3d/klipper)
plus a small set of changes for the Turn machines: a cartesian printer
whose bed is carried by three independent vertical motors (Z, A, B),
optionally with a rotary axis and with the derived horizontal bed joint
carriages.  One repository, one build, one firmware: which machine a
build behaves like is decided entirely by the machine's `printer.cfg`.

This file is the single place that records **what** the fork changes,
**why**, and **how to re-verify it** after pulling a new upstream
version. Keep it up to date whenever a fork change is added, removed,
or moved. It is written for both humans and coding agents.

For the architecture - how the axis roster works, what the kinematics
engine does, and how to configure each machine - see
[docs/Turn_Kinematics.md](docs/Turn_Kinematics.md), or the illustrated
version in [docs/Turn_Kinematics_Architecture.pdf](docs/Turn_Kinematics_Architecture.pdf)
(rebuild it with `docs/build-architecture-pdf.sh` after editing the HTML
source beside it).

## 1. Branch and update strategy

- `upstream` remote: https://github.com/Klipper3d/klipper.git
- The fork lives as a short stack of commits on top of `upstream/master`.
  Never merge upstream into the fork; rebase the fork onto upstream so the
  stack stays small and reviewable.
- Update procedure:
  1. `git fetch upstream`
  2. `git rebase upstream/master` on the fork branch; resolve conflicts
     using the rules in section 3.
  3. Run the "new upstream code" checklist in section 6.
  4. Run the verification in section 7.
  5. Verify on the machine (homing, probing, z_tilt, a short print).
- The pre-port state of the old fork is tagged `pre-upstream-port-2026-09`.

## 2. Axis layout (the core invariant)

Upstream Klipper plans three kinematic axes (x, y, z) followed by the
extruder and any "extra axes".  **This fork does not hard-code a number
of axes at all.**  The kinematics class owns the roster and the core
reads it:

```
index:  0  1  2  ...  K-1   K    K+1...
axis:   <the kinematics' axis letters>   e    extra axes
```

- `kin.axis_names` is the roster, one lower-case letter per kinematic
  axis, in order.  A kinematics that declares nothing gets upstream's
  `"xyz"`, so every stock kinematics runs with exactly three axes and
  upstream's behaviour.
- The extruder is at index `K = len(axis_names)`; any "extra axes"
  (`manual_stepper GCODE_AXIS`) follow it.
- `toolhead.get_axis_names()`, `get_axis_count()` and
  `get_extruder_index()` are the only supported way to ask.  Never write
  a literal axis index.
- `klippy/axis_roster.py` answers the machine-shaped questions: which
  axes and which steppers carry the bed, and which steppers are derived
  rather than commanded.  Probing and bed levelling go through it.
- The compiled C code carries `KIN_AXES` (8) axes in `struct coord` as
  an array; `trapq_get_kin_axes()` reports that maximum and the toolhead
  refuses a roster larger than it.

The Turn machines therefore have:

| kinematics       | roster    | extruder index |
|------------------|-----------|----------------|
| `cartesianxy3z`  | `xyzab`   | 5              |
| `cartesianxy3zr` | `xyzabr`  | 6              |
| stock (cartesian, corexy, delta, ...) | `xyz` | 3 |

### Move distance

Upstream measures a move by the euclidean distance over x, y and z.  The
kinematics may instead publish `distance_groups`, a list of axis-index
tuples.  Each group contributes the euclidean norm of its axes and the
move distance is the **largest** group, so axes in different groups each
get the whole move time rather than sharing it.

- One group over every axis reproduces upstream exactly, and that is the
  default for a kinematics that publishes nothing.
- The Turn machines use `[(0,1), (2,), (3,), (4,)]`: the gantry in one
  group and each bed motor in its own.
- An axis in **no** group is carried along by the other axes and never
  makes a move longer; when it is the only axis moving, the largest
  kinematic axis distance is the fallback so that it still moves.  This
  is what `motion_mode: slaved` on a rotary axis does.

Consequences that every upstream update must be checked against:

| Upstream pattern                          | Fork equivalent                              |
|-------------------------------------------|----------------------------------------------|
| `axes_d[:3]`, `pos[:3]`, `pos[3:]`        | `[:naxes]`, `[naxes:]`                       |
| `range(3)`, `(0, 1, 2)`, `[0, 1, 2]`      | `range(naxes)`                               |
| `"xyz"`, `'XYZ'`, `'XYZE'`                | `toolhead.get_axis_names()` (+ `'E'`)        |
| extruder index `3`, `e_index + 3`         | `toolhead.get_extruder_index()`              |
| `[0., 0., 0., 0.]` positions              | `[0.] * (naxes + 1)`                         |
| "the Z axis carries the bed"              | `axis_roster.get_bed_axes(printer)`          |
| "these are the Z steppers"                | `axis_roster.get_bed_steppers(printer)`      |
| `trapq_append(..., x, y, z, ...)`         | `(..., naxes, start_pos, axes_r, ...)`       |
| `trapq_set_position(tq, t, x, y, z)`      | `(tq, t, naxes, pos)`                        |
| `itersolve_set_position(sk, x, y, z)`     | `(sk, naxes, coord)`                         |
| `itersolve_calc_position_from_coord(...)` | `(sk, naxes, coord)`                         |
| `itersolve_is_active_axis(sk, 'z')`       | axis **index**, not a letter                 |
| `gcode.Coord` with x, y, z, e             | one attribute per roster letter, plus `e`    |

`gcode.Coord` is a single class that is re-shaped in place by
`gcode.set_axis_names()` when the kinematics loads.  It must stay one
class object: config sections are loaded before the toolhead, so modules
capture a reference to it before the roster is known.

Stock kinematics still hand three- or four-element lists to the core.
The core tolerates that: `stepper.pad_coord`, `toolhead.set_position`,
`homing.home_rails` and `HomingMove.calc_toolhead_pos` pad short lists.

## 3. Conflict resolution rules

- In a conflict inside a file listed in section 4, keep upstream's
  structure and re-apply the fork's semantic change (usually one of the
  substitutions in the table above). Do not resurrect old fork code.
- If upstream adds a new place that indexes positions with `3`, `[:3]`,
  `"xyz"` or similar, decide whether it refers to the kinematic axes
  (then convert) or to something else (then leave it). Section 6 has the
  grep that finds these.
- If upstream changes a C signature that carries coordinates
  (`trapq_append`, `trapq_set_position`, `itersolve_*`), update
  `klippy/chelper/__init__.py` and **every** Python caller.
  `grep -rn "trapq_append(\|itersolve_set_position(\|calc_position_from_coord(" klippy`
  lists them.

## 4. Files changed relative to upstream

Grouped by the commits of the original port. The rationale column is the
thing to preserve; the exact lines may move as upstream evolves.

### 4.1 C helper (`klippy/chelper/`)

| File | Change | Why |
|------|--------|-----|
| `trapq.h`, `trapq.c` | `struct coord` is `double axis[KIN_AXES]` with `x, y, z` kept as names; `trapq_append`, `trapq_set_position` take a count and an array; `pull_move` carries arrays; `trapq_get_kin_axes()` and `trapq_fill_coord()` added | the number of kinematic axes comes from the kinematics at runtime |
| `itersolve.h`, `itersolve.c` | `AF_AXIS(i)` active flags; `check_active` loops; `itersolve_is_active_axis` takes an index; `itersolve_calc_position_from_coord` and `itersolve_set_position` take a count and an array | same |
| `kin_idex.c` | copies every axis into the transformed move | keep the dual-carriage wrapper coordinate-complete |
| `kin_axis.c` | **fork-only** | one pass-through stepper solver for any axis index (replaces `kin_cartesianxy3z.c`) |
| `kin_bedjoint.c` | **fork-only** | the derived bed joint carriage solver |
| `__init__.py` | CFFI declarations for all of the above; `TRAPQ_KIN_AXES` is checked against the compiled `KIN_AXES` at startup | a silent mismatch would corrupt every motion report |
| `klippy/stepper.py` | `KIN_AXIS_NAMES` / `set_axis_names()` / `pad_coord`; `is_active_axis` accepts a letter or an index | stock kinematics pass three coordinates |

### 4.2 Motion core and g-code

| File | Change | Why |
|------|--------|-----|
| `klippy/toolhead.py` | the axis roster and `distance_groups` come from the kinematics (`_setup_axes`); `calc_move_distance()`; junction cosine over the roster; the extruder index is `axis_count`; `trapq_append`/`trapq_set_position` take arrays; `move()` flushes lookahead when `check_move` rejects a move; `max_z_velocity`/`max_z_accel` on `[printer]` with `get_max_z_velocity()`, `set_max_velocities(..., max_z_velocity, max_z_accel)`, status fields, `SET_VELOCITY_LIMIT Z_VELOCITY= Z_ACCEL=` | any axis count; shared vertical speed limits |
| `klippy/axis_roster.py` | **fork-only** helper: axis names/count, extruder index, bed axes, bed steppers, derived steppers, bed-relative position helpers | one place asks the kinematics instead of many literals |
| `klippy/gcode.py` | `Coord` is re-shaped in place by `set_axis_names()`; one attribute per roster letter plus `e` | a reference captured before the toolhead loads must stay valid |
| `klippy/extras/gcode_move.py` | positions, `axis_map` and every axis-naming command (G1, G92, M114, M221, SET_GCODE_OFFSET, SAVE/RESTORE_GCODE_STATE, GET_POSITION) built from the roster | `G1 A.. B.. R..` and offsets on any axis |
| `klippy/extras/homing.py` | roster-driven distances, axis letters and padding; `G28` axes from the roster; `_probing_home` applies the probed Z correction to every bed axis; `probing_move` calls `kin.set_probing(True/False)` around the move.  `cmd_G28`'s body is split out as `PrinterHoming.home_axes(axes=None)`, with `axes_from_command(gcmd)` for the parsing.  A completed home sends **`homing:home_axes_end`** with the `Homing` object, after the move and only on success | homing with extra axes; safety checks off while probing.  Sending `G28` as a command is **not** a way to home a chosen set of axes: a machine with `[homing_override]` replaces that command wholesale and the override is all-or-nothing, so naming one axis runs the whole override script.  Host code that must home exactly what it asks for calls `home_axes`.  The event is where a module that owns which carriage should be active hooks in: `home_axes` is the single point G28, a `[homing_override]` script's inner `G28` and a direct caller all pass through, and unlike `homing:home_rails_end` it fires once, at the end |
| `klippy/kinematics/extruder.py` | array `set_position` and `trapq_append`; **maximum extrusion cross-section check is not enforced** (only logged) | move distance includes bed travel, so the ratio is not meaningful on this machine |
| `klippy/kinematics/rotary_delta.py` | array-form C calls | |
| `klippy/extras/manual_stepper.py`, `force_move.py` | single-axis private trapqs; `SET_KINEMATIC_POSITION` and `SET_HOMED`/`CLEAR_HOMED` follow the roster | |
| `klippy/extras/motion_report.py` | trapq dumps and live position sized from the roster | |
| `klippy/extras/exclude_object.py`, `tuning_tower.py`, `hall_filament_width_sensor.py`, `tsl1401cl_filament_width_sensor.py` | extruder index from the toolhead | |
| `klippy/extras/gcode_arcs.py` | every kinematic axis outside the arc plane is interpolated linearly along G2/G3; `R` is only rejected as a radius when the machine has no R axis | |
| `klippy/extras/homing_override.py` | `set_position_<axis>` options discovered from the config, mapped through the roster | |
| `klippy/extras/stepper_enable.py` | `clear_homing_state()` over the roster on motor off | |
| `klippy/extras/safe_z_home.py` | the hop and the bed homing use `axis_roster.get_bed_axes` | |
| `klippy/extras/display/display.cfg` | position line shows A and B | |

### 4.3 Kinematics (fork-only files)

One engine, a module per machine flavour.  A flavour declares its axis
roster and nothing else; everything else is shared.

| File | Purpose |
|------|---------|
| `klippy/kinematics/axis_kinematics.py` | The engine.  Builds a rail per axis from an `AxisDef` list (letter, config section, motion group), plus optional `[dual_carriage]` and `[bed_joint_carriages]`.  Motion groups: `PLANAR` (one euclidean group at `max_velocity`/`max_accel`), `VERTICAL` (one group each at `max_z_velocity`/`max_z_accel`, and these are the bed axes), `ROTARY` (own limits from `max_<axis>_velocity`/`max_<axis>_accel` on `[printer]`).  Homing: coordinated fast approach of all the vertical axes (`HomingMove` on their endstops, back off 2 mm) then individual homing per axis, then the planar axes, then anything else with an endstop.  `check_move` range-checks every axis and limits speed and acceleration so the group that needs the most time sets the move duration.  `BareAxisRail` serves an axis configured without an endstop. |
| `klippy/kinematics/axis_kinematics.py` (status) | `get_status` publishes `bed_axes` - the letters of the vertical-group axes - beside `homed_axes`.  It is there for the g-code macros: one that moves the bed has to move every bed motor by the same amount or it tilts the plate, and Jinja cannot ask `axis_roster` which motors those are |
| `klippy/kinematics/cartesianxy3z.py` | `kinematics: cartesianxy3z` - the roster `x y` (planar) + `z a b` (vertical). |
| `klippy/kinematics/cartesianxy3zr.py` | `kinematics: cartesianxy3zr` - the same plus `r` (rotary). |
| `klippy/kinematics/bed_joint_carriages.py` | `[bed_joint_carriages]`: the two horizontal bed joint slides, derived from the bed pose rather than commanded.  `travel_check: sampled|endpoints` and `homing_mode: detached|attached` select between the two implementations we have run. |
| `klippy/kinematics/cartesianxy3z_safety.py` | Bed joint geometry checks (`[CartesianXY3ZSafety]` section, `CHECK_CARTESIANXY3Z_SAFETY`, `PREVIEW_MOVE`).  Pure fork code.  It is specific to the three-vertical-axis bed and indexes z, a and b at 2, 3 and 4, which holds for every flavour that enables it.  The \|A-B\| limit while Z is off-centre is `max_ab_discrepancy` (default 300 mm; was a hard-coded 15 mm, too tight for a levelled plate).  Every config in this tree - `printers/turn-v4/printer.cfg` and all of `sim/printer.sim*.cfg` - sets `disable_safety_checks: True`, so no sim run and no print exercises any of it; `test/test_safety_checks.py` drives `check_move` directly against `printers/turn-v4/printer.cfg`'s own values instead.  Two latent points that test records rather than changes: the module keeps **two** hand-maintained default blocks (section present / section absent) and they already disagree - `extruder_width_tip_to_y` is 33.5 with a section and 6.5 without, which more than halves the A/B rail keep-out for a machine that configures no section - and `max_ab_discrepancy` is the one option no shipped config sets, so its default is live |
| `config/example-Turn-V2.cfg`, `config/example-cartesianxy3z-full.cfg`, `config/example-cartesianxy3zr.cfg`, `config/example-bed-joint-carriages.cfg`, `printers/*/printer.cfg` | machine configs.  `_CLIENT_LINEAR_MOVE` (the Mainsail/Fluidd jog macro) passes A, B and R: the stock macro knows only X/Y/Z/E and silently dropped them.  Any client macro taken from upstream that hard-codes X/Y/Z drops the bed axes the same way.  `config/turn-client-macros.cfg` is the shared, roster-driven version of that whole macro set; `printers/turn-rot/printer.cfg` includes it, while `printers/turn-v4/printer.cfg` still carries its own copy - it has per-tool filament handling and a line-seek resume that the shared file deliberately leaves to a hook |
| `printers/<machine>/` | **fork-only** one folder per real machine, holding the `printer.cfg` it boots from and the files it includes.  `printers/turn-v4/` is the machine as of 2026-12-09, ported to this build: `cartesianxy3z` + `[bed_joint_carriages]` instead of `cartesianxy3z2h` with real homed U/V axes, and `[tool_changer]` instead of hand-written `T0`/`T1` macros.  `printers/turn-rot/` is the rotary machine as of 2026-12-15 (`cartesianxy3zr`, hand-written `T0`/`T1`, guided rotary homing), with the fixes its own header lists: the shared client macros, `[firmware_retraction]` so `SET_RETRACTION` resolves at all, `SET_HOMED=r` on `ROT_TEST` (without it `SET_KINEMATIC_POSITION` declares **every** axis homed), and the absolute bed move dropped out of `TURNROT_HOME_3`, because the three bed endstops read 354.6 / 307.7 / 307.2 and sending all three to one height converts that 47 mm spread into 47 mm of tilt.  A line-by-line check against the machine file on 2026-12-15 withdrew one of those changes: `DRIVER_CHECK`'s `STEPPER=e1` was already right, because `TMCCommandHelper` registers `DUMP_TMC` under `config.get_name().split()[-1]`, so `[tmc2209 manual_stepper e1]` answers to `e1`.  The machine's 2026-12-15 file then retired that stepper outright: T0's extruder moved onto its pins, T1 became a real `[extruder1]`, a `[heater_bed]` appeared, the hotend fan moved to the Octopus, `[pause_resume]`/`[display_status]` are declared locally, `disable_safety_checks` went to `False`, and each tool change ends with `G28 X` rather than driving the other carriage to a fixed X - every one of those lines is marked `MACHINE 12-15`.  Three things in that file were deliberately not taken across: its pasted-in copy of the TurnV4 client macros (the shared include replaces it, and that copy calls an undefined `SNIP`, has no `M83`/`G90` in `PAUSE`, parks the bed with an absolute `G1 Z300 A300 B300`, ignores the `X=`/`Y=` passed to `_TOOLHEAD_PARK_PAUSE_CANCEL`, and drops `R` from the jog), the deletion of TODO 1 (`rotation_distance` is still uncalibrated - the values did not change, and the edit left a stray `#` welded to a rule line, so it reads as a lossy round-trip), and its stripped comments and normalised floats.  `printers/README.md` states the convention.  These are reference copies of what is on the Pi, so a difference between the two is a bug in one of them |
| `config/turn-client-macros.cfg` | **fork-only** | drop-in replacement for the PAUSE / RESUME / CANCEL_PRINT / `_TOOLHEAD_PARK_PAUSE_CANCEL` / `_CLIENT_*` macros that `mainsail.cfg` installs, included after it so it wins.  The stock set knows four g-code letters - X, Y, Z and E - which is wrong twice over here: its jog macro drops A, B and R, so those buttons move nothing, and its pause park lifts Z alone, which on a three-screw bed *tilts* the plate into the part rather than backing it away.  Nothing in the file names an axis: the bed roster comes from `printer.toolhead.bed_axes` and the g-code letters from `printer.gcode_move.axis_map`, so one file serves `xyzab`, `xyzabr` and a plain cartesian.  On a klippy older than the `bed_axes` status key the roster cannot answer, and rather than tilt the plate the bed moves refuse - which is safe and also leaves the machine with no working `PAUSE`; `_TURN_CLIENT`'s `variable_bed_axes` is the bridge, letting the machine config declare its own letters, with the status key still winning wherever it exists, so the declaration is inert once klippy is updated.  With neither source the bed moves raise and name both ways out, and a letter that is not an axis on the machine raises before anything moves.  Every bed move applies the SAME delta to every bed axis - the difference between the motors is the tilt - and clamps to the room the tightest of them has left, in g-code coordinates: the axis limits are kinematic, so the current offset is taken off them first.  `variable_bed_away` states which way the bed coordinate runs and is the one value a machine must get right.  No park point is invented: with `park_x`/`park_y` unset the toolhead stays where it is.  `_TURN_PAUSE_FILAMENT` and `_TURN_RESUME_FILAMENT` are hooks a machine overrides.  `_TURN_BED_TO HEIGHT=` is the tilt-preserving counterpart of a plain `G1 Z<h> A<h> B<h>`: it puts the FIRST bed axis where it is asked and carries the others by the same delta, so a bed brought to the probe arrives with its tilt intact.  It does not clamp - a height outside the rails is a mistake worth hearing about, so it refuses and names the axis |
| `config/rotary-axis.cfg` | **fork-only** | drop-in overlay that adds the R axis to an existing XY3Z machine config.  Included as the last line of a machine's `printer.cfg`, it overrides `kinematics` and adds the rotary limits without touching any other `[printer]` option, so commenting the include out reverts the machine.  Klipper applies include overrides linearly, which is what makes this work |
| `sim/printer.sim.ztilt.cfg` | **fork-only** | a levelling profile with `[z_tilt]` and deliberately no `[probe]`, so `Z_TILT_ADJUST` falls back to manual probing and the trigger heights come from the g-code.  That is what makes the levelling direction testable in a simulator |
| `gcode/ztilt_sign_check.gcode` | **fork-only** | states a bed 0.8 mm out of level at B and answers the manual probe at each point, so the correct correction is known in advance.  The gate asserts the magnitude and sign, not convergence: a static g-code file states its own trigger heights, so a second pass cannot prove the first one levelled anything |
| `gcode/rotary_travel_check.gcode` | **fork-only** | finishes at a non-zero angle.  `rotary_smoke.gcode` returns R to zero, so its final position cannot show whether R moved at all |
| `docs/Turn_Kinematics.md` | **fork-only** architecture and configuration guide |
| `docs/Turn_Kinematics_Architecture.html` / `.pdf`, `docs/build-architecture-pdf.sh` | **fork-only** the same guide with diagrams, and its build script |

Adding a flavour is a new module with a roster and a `load_kinematics`
that calls `AxisKinematics`.  Do not subclass an existing flavour.

### 4.4 Probing and bed levelling

| File | Change | Why |
|------|--------|-----|
| `klippy/extras/probe.py` | `bed_lift_coord()` / `bed_descend_position()` move every bed axis by the same **delta** as Z (used by PROBE_CALIBRATE, PROBE_ACCURACY, sample retract, `ProbePointsHelper._raise_tool`, `DescendToEndstopHelper`); `LookupZSteppers` takes `axis_roster.get_bed_steppers`; `probe_travel_limit` option (default `max(-1.5, position_min)`); a `PROBE_TRAVEL_LIMIT=` parameter overrides it for one probe (never below `position_min`) | the bed motors carry the bed together; a z_tilt correction between them must survive probe lifts; the probe trigger must halt all of them |
| `klippy/extras/load_cell_probe.py` | uses `probe.bed_descend_position`, `probe_travel_limit` and `axis_roster.bed_delta_position` | same |
| `klippy/extras/z_tilt.py` | `ZAdjustHelper` takes its steppers from `axis_roster.get_bed_steppers`; when they map to different axes it uses `_adjust_axes`: one coordinated move (mean-relative corrections) and session g-code offsets so every bed axis reports the same coordinate.  Stock multi-Z path kept for other kinematics.  **The correction is `curpos + (adj - mean)`** - an adjustment is the fitted bed height at that screw, so a positive value moves that screw away from the nozzle, matching what upstream's detach/reattach walk produces.  **The offsets are shifted by the distance each axis moved, not assigned absolutely**, so offsets this module does not own (tool change, babystep, probe calibration) survive a levelling pass | per-axis levelling of the bed |
| `klippy/extras/bed_mesh.py`, `bed_tilt.py`, `z_thermal_adjust.py` | Z adjustments applied to every bed axis (`bed_tilt` reads a `<axis>_adjust` option per extra bed axis); the rapid scan's lift and descent go through `axis_roster.bed_lift_coord` | a scan must run over the bed as levelled, not over a plate flattened by its own lift |
| `klippy/extras/bed_joint_calibrate/` (fork-only package), `klippy/extras/bed_joint_sim_probe.py` | `BED_JOINT_CALIBRATE` / `BED_JOINT_APPLY` / `BED_JOINT_VERIFY`: probes the bed at tilted poses through the stock probe session and fits the A/B/Z pivots and the A/B endstop errors.  Uses `probe.start_probe_session` / `run_probe` / `pull_probed_results` and reads the trigger as **`ProbeResult.test_z`**: upstream's index 2 is `bed_z`, which has the probe's `z_offset` taken off, and using it shifts every touch by `z_offset`.  Sends `PROBE_TRAVEL_LIMIT=` per probe (a tilted contact lies far past the configured limit).  `APPLY` stages `a_joint_home_x`/`b_joint_home_x` in `[bed_joint_carriages]` (the v3 fork used `[cartesianxy3z2h]`), `[z_tilt] z_positions`, `[CartesianXY3ZSafety]` and the A/B `position_endstop`, only for sections that exist.  `APPLY` shifts a rail's `position_endstop`, `position_max` **and** `position_min` by the same amount: the fit corrects where the switch is known to be, not where the rail moved to, and `position_max - position_min` is the span the coordinated bed homing interpolates against - moving one end alone would tilt the bed on the way up.  Both commands refuse to run unless every axis in the roster is referenced and any axis outside the bed model (the rotary R) sits at its zero, because the fit is a function of the three lifts alone and a run at another angle probes different points of the plate.  `[bed_joint_sim_probe]` replaces the probe with a simulated bed for the Docker sim; it refuses to load without `no_physical_bed: True`, says so on the console at the start of every run and at both ends of the fit report, and `APPLY` will not stage or write a simulated fit without `FORCE=1` - a section left behind after a sim run would otherwise put invented endstops into `printer.cfg` on the next `SAVE_CONFIG` | the bed joint geometry is measured, not taken from drawings |
| `klippy/extras/manual_probe.py` | `move_z` jogs every bed motor together through `axis_roster.bed_lift_coord` | jogging the z axis alone tips a multi-screw bed, so the height being calibrated would not be the height printed at |

### 4.5 Print recovery and estimation

| File | Change |
|------|--------|
| `klippy/extras/virtual_sdcard.py` | tracks the last SD line whose moves reached the step generator (`last_flushed_line_num`, `last_flushed_line` in status; logged on shutdown), reports the resume point on M26 and print start |
| `klippy/extras/print_estimator.py` (fork-only) | API endpoint `estimate_file`: runs a batch klippy with `[move_capture]` to estimate print time and per-move trapezoids |
| `klippy/extras/move_capture.py` (fork-only) | wraps `toolhead.lookahead.flush` and writes one JSON line per move. **Depends on the private `LookAheadQueue.flush` API; re-check after every upstream toolhead change.** |
| `klippy/extras/home_check.py` (fork-only) | `[home_check]`: on every re-home of X, Y or the dual carriage, reports how far the positions were off since the previous homing, in mm and in full steps (lost steps show as whole full steps; under a full step is switch repeatability).  `HOME_CHECK AXIS=X\|Y` touches the switch without re-homing; it runs from the print file (or paused), never from the console while a file prints.  `REHOME_XY [AXES=XY]` lowers the bed axes to `park_bed`, homes the axes, and returns X/Y and then the bed to where they were, for the print file at layer or tool changes.  It homes through `PrinterHoming.home_axes()` rather than by sending `G28`, because `[homing_override]` replaces the `G28` command and is all-or-nothing - on TurnRot (`config/turnrot-homing.cfg`) that override disables the rotary stepper, homes every axis with a bare `G28`, prompts the operator to mount the rotary guides and then calls `PAUSE_BASE`, so a mid-print re-home of two axes would stop the print and wait for a human.  (`Z_TILT_ADJUST` is in `TURNROT_HOME_3`, an operator step after the override, not in the override itself.)  The test fakes raise if a `G28` script is sent, so a regression to the command path fails loudly.  Homing X homes both carriages and always ends with carriage 0 active (idex_modes, upstream and v3 alike), so REHOME_XY wraps it in `SAVE/RESTORE_DUAL_CARRIAGE_STATE ... MOVE=0`: T1 keeps its own carriage.  A bare `G28 X` with T1 active still leaves carriage 0 active with T1's extruder and offsets.  That wrap is a `try`/`finally`: a `G28` that fails must not hand a T1 print back to T0's carriage.  `[tool_changer]` re-asserts its own tool's carriage on `homing:home_axes_end`, so on a machine with one this save/restore is redundant; it stays for the two cases the event does not cover - dual carriages with no `[tool_changer]`, and a home that FAILED, where `home_axes` raises before sending the event.  The axis letter of a dual carriage comes from `axis_roster`, not from indexing `'XYZ'`, so it is right on every flavour.  Hooks `homing:home_rails_begin/end`, `kin.rails`, `kin.dc_module` (`get_axes`, `get_primary_rail(axis)`) and `virtual_sdcard.is_cmd_from_sd`; bed axes come from `axis_roster` |
| `klippy/extras/motor_load.py` (fork-only) | `[motor_load]`: a CSV of the TMC drivers' load readings (`sg_result`, `cs_actual`, `pwm_scale_sum/auto`, `stealth`, `stst`) with the file line last sent to the motors and the live position, started and stopped with the print (`MOTOR_LOAD_START/STOP`).  Reads registers over SPI/UART from the host, so the rate is limited (default 5/s) and `interval` has a floor of `MIN_INTERVAL` = 0.1 s: one sample is a blocking `get_register` per register per driver inside a reactor timer, which on this machine is a dozen synchronous round-trips over a bit-banged software SPI bus in the middle of a print.  The position columns come from `axis_roster`, so the rotary flavour gets a column of its own instead of having it dropped off the end.  `sg_result` is valid only in spreadCycle on a 5160/2130 and every driver here runs `stealthchop_threshold: 999999`, so read the per-sample `stealth` column before believing a load figure.  Uses `mcu_tmc.get_fields().lookup_register` and `get_register` |
| `klippy/extras/print_journal.py` (fork-only) | `[print_journal]`: one JSON line per event that changes where the nozzle is (operator scripts from the API, tracked commands with their offsets before/after, tool changes, probe results, home checks, print state), with the file line, to `journal-*.jsonl` and klippy.log.  Live checks: a tool change must move the offset by the configured `tool_offset_<extruder>`; `CALIBRATE_Z_OFFSET` must apply what its probe measured to every bed axis; `RESTORE_GCODE_STATE` undoing offsets; offsets changed outside any tracked command.  It wraps registered commands and the `gcode/script` webhook (private `webhooks._endpoints`), so **re-check both after an upstream gcode/webhooks change**.  The v3 fork's "Z_TILT_ADJUST with T1 loses its offset" check is deliberately absent: this port's z_tilt shifts offsets, so nothing is lost.  `tool_offset_<extruder>` takes one value per kinematic axis and the count is checked at ready against the roster rather than at config time against a fixed five, so the rotary flavour's six-value form is accepted and a wrong count is still named |
| `klippy/extras/pause_resume.py` | `keep_offsets` (default True): `RESUME` carries the g-code offset changes made while paused (babystep, tool change, Z calibration) into the saved `PAUSE_STATE`, so the nozzle returns to the same point of the print in the new offsets.  Stock restores the offsets saved at `PAUSE`, which undoes them.  `RESUME KEEP_OFFSETS=0` is one stock resume.  Writes into `gcode_move.saved_states['PAUSE_STATE']` |

### 4.6 Simulator and firmware

| File | Change |
|------|--------|
| `Dockerfile.sim`, `docker-compose.sim.yml`, `sim/` | Linux host MCU simulator (see `sim/entrypoint.sh`); `KLIPPER_CFG` can be overridden to start any sim profile.  `sim/printer.sim.cfg` also loads `[home_check]`, `[print_journal]` and `[motor_load]` (the last with `auto: False`, since the simulation has no TMC drivers), so every flavour profile boots the print tools as well as the kinematics - the rotary overlay re-declares `tool_offset_extruder1` with six values, which is what proves the arity follows the roster |
| `src/linux/gpio_sim.c` (fork-only) | simulated GPIO, swapped in for `src/linux/gpio.c` by the sim entrypoint only |
| `src/Kconfig`, `src/linux/Kconfig`, `src/sched.c`, `src/stepper.c` | `STEPPER_PAST_THRESHOLD_US` / `SCHED_TIMER_PAST_THRESHOLD_US` (1000/0 us on real MCUs, 500 ms on the Linux process) replace the hard-coded "too far in past" limits |
| `.gitattributes`, `.gitignore` | LF for scripts; ignore IDE folders |

### 4.7 Tests and verification assets

| File | Change | Why |
|------|--------|-----|
| `scripts/check_whitespace.sh` | prunes `test/reference` from the scan | the vendored reference package must stay byte-identical to its source, so it is not reformatted to Klipper's conventions |
| `test/reference/printerkin/` | **fork-only**, vendored **verbatim** from the Turn-Motion reference implementation | it is the independent oracle the derived bed joint solver is checked against; do not reformat it, do not "fix" it, re-vendor it if its source changes |
| `test/test_axis_motion.py` | **fork-only** | the axis roster, distance groups, move checking, both rotary modes, the derived carriage range check, and the order `G28` homes the axes in.  The order is a safety property, not a preference: the bed endstops are at the far end of travel, so homing a bed motor drives the plate *away* from the nozzle, and homing the gantry first would sweep a nozzle across a bed left wherever the last print put it.  Nothing else in the suite asserts it, so a refactor of `_do_home` could silently reverse it |
| `test/test_bed_transforms.py` | **fork-only** | the bed-adjusting g-code transforms, which have no upstream test of their own |
| `test/test_z_tilt.py` | **fork-only** | the direction of the bed levelling correction, and that a levelling pass preserves offsets it did not set.  Getting the direction wrong does not fail loudly - it doubles the tilt - so it is pinned three ways: upstream's walk replayed, the coordinated move driven with a stubbed toolhead, and a simulated plate on the real screw geometry |
| `test/test_z_tilt_command.py` | **fork-only** | a real `Z_TILT_ADJUST` end to end, through the real g-code dispatcher, `gcode_move`, probe point helper and manual probe helper, against a simulated plate on the real screw geometry.  Complements `test/test_z_tilt.py`: that one checks the arithmetic, this one checks the command.  Its bed model is derived from what the probe measures rather than from upstream's stepper walk, so the two agreeing is evidence rather than a shared assumption.  Also asserts that the wrong sign and an assigned - rather than added - offset both fail it |
| `test/bed_joint/` | **fork-only** | the TurnV4 print tools against fakes of the printer objects they touch: `test_home_check.py` (touches, re-home shift, steps, `REHOME_XY`, and that a failed re-home still restores the carriage), `test_motor_load.py` (with the real TMC register tables; the CSV's position columns across both rosters, and the sampling-interval floor), `test_pause_resume.py` and `test_print_journal.py` (with the real `gcode_move`, including the per-roster `tool_offset_` arity).  The fakes are parametrised by axis roster, so each file runs its cases on `xyzab` and on `xyzabr`.  Each runs standalone: `python test/bed_joint/test_home_check.py` |
| `test/test_safety_checks.py` | **fork-only** | `[CartesianXY3ZSafety]`'s `check_move`, against `printer.cfg`'s own values: the A/B coupling and gap, the rail limits, the nozzle/bed collision, the A/B rail keep-out in Y, that the midpoint of a move is sampled and not only its ends, and that `max_ab_discrepancy` admits the calibration's +-15 degree poses at 300 mm while refusing them at the old 15.  It exists because every config in the tree disables the module, so nothing else runs a single one of those checks |
| `test/test_uv_derived.py` | **fork-only** | the derived carriage equations against `test/reference`, with the compiled C solver required |
| `test/test_idex_carriages.py` | **fork-only** | the config-time refusal of a zero clearance on a pair, stated and derived, and that a partnerless carriage keeps 0; plus the real `DualCarriages.get_kin_range` for two carriages that share an axis: the two gantries home away from each other, so the pair goes through the clearance branch, and gantry 2's travel is held `safe_distance` clear of wherever gantry 1 is actually parked - not of its rail end.  Pins that `safe_distance: 0` removes that limit outright, which is correct for two X carriages on different gantries and wrong for the gantries themselves.  Nothing else covers it: the tool_changer tests fake the carriage module, and a sim profile cannot easily assert on a move being refused |
| `test/test_tool_changer.py` | **fork-only** | real tool changes through the real g-code dispatcher, `gcode_move` and `PrinterHoming` (only the rails are faked, by the test's `kin.home`): that offsets are applied as a difference and so leave babysteps and `z_tilt` corrections intact, that three carriages work (where `CARRIAGE=0\|1` stops resolving), that the carriage is re-asserted after a full `G28`, after a `G28 X Y`, after a bare `home_axes()` call with no command in front of it - the `REHOME_XY` path - and when the extruder already matches, that the bed is lifted by an equal delta before anything moves sideways, and that a roster which cannot be right is refused at startup.  Every one of those has been checked by breaking the module and watching the test fail |
| `test/test_config_templates.py` | **fork-only** | parses every machine config and shared macro file the way Klipper does - `RawConfigParser(strict=False, inline_comment_prefixes=(';','#'))` - compiles every `*gcode` option with the same Jinja delimiters `gcode_macro.py` uses, and `literal_eval`s every `variable_`.  Nothing else checks `printers/*/printer.cfg` at all: those files name real MCU pins and include files that live on the printer, so they are never booted here.  The trap it exists for is the parser/Jinja interaction - the inline-comment prefix means a Jinja comment cannot be used in a Klipper config at all, because the ` #}` that closes it is stripped before Jinja ever sees it |
| `sim/verify-axes.sh` | **fork-only** | one build, every unit suite (`test/bed_joint/` included, looped so a new one needs no edit here) and eight batch profiles: the gate for every flavour |
| `sim/compare_moves.py` | **fork-only** | diffs two `[move_capture]` captures move by move |
| `sim/printer.sim.turnrot.cfg`, `gcode/turnrot_pause_check.gcode` | **fork-only** | `config/turn-client-macros.cfg` against real rails and real limits on the six-axis machine.  Ten `GET_POSITION` readings, with arithmetic that was known before the run: the bed starts 0.2 and 1.0 mm out of level and has to still be, through a pause, a resume, a relative jog and a clamped clearance; the clearance is 5 mm where there is room and exactly 2.0 mm where Z has 2.0 mm left, on **all three** axes; the jog reaches R; the retract is 1 mm, not the 501 mm an absolute `G1 E-1` against an E origin of 500 would wind in; and `_TURN_BED_TO HEIGHT=200` on a bed at 305 / 305.4 / 306.2 lands the first axis on 200 while the other two keep their 0.4 and 1.2, where a plain absolute move would have made all three 200.  Every check was revert-proved by breaking the macro: a Z-only lift reports `pause tilted the bed: Z/A/B moved [5.0, 0.0, 0.0]`, a stock X/Y/Z/E jog reports `jog R: 0.0, expected 30.0`, and dropping `M83` reports `the pause retract: -501.0` |
| `sim/printer.sim.rotary.cfg`, `sim/printer.sim.uvderived.cfg`, `sim/printer.sim.gantry.cfg` | **fork-only** | thin overlays that `[include]` the baseline profile and override only what differs.  The gantry profile is three tools on two gantries - three carriages on X, two on Y - and is the only place the real `idex_modes` runs past the stock two-carriage case |
| `gcode/bed_pose_smoke.gcode`, `gcode/rotary_smoke.gcode` | **fork-only** | motion exercises for the batch-mode runs |
| `gcode/gantry_tool_check.gcode` | **fork-only** | three tools on two gantries against the real modules: a tool selected on two axes at once, the gantry the incoming tool rides on left alone, and a mid-file `G28` after which **both** of the active tool's carriages are active again |
| `gcode/tool_change_check.gcode` | **fork-only** | real tool changes against the real `[dual_carriage]` module, rails and limits: a move legal only for the second carriage, a `G28` in the middle of the file that must leave the active tool's carriage active, and the clearance lift skipped when the bed is at the end of its travel straight after homing |
| `test/bed_joint/test_command.py`, `test_fit.py`, `test_geometry.py`, `test_machine_toml.py`, `test_plan.py`, `test_report.py`, `test_verify.py`, `fakes.py`, `support.py`, `*.toml` | **fork-only** | `BED_JOINT_CALIBRATE` end to end against a simulated machine, through upstream's real `SampleAveragingHelper` and `DescendToEndstopHelper` (only the pin and homing are faked).  The fake probe has a non-zero `z_offset`, so reading `bed_z` instead of `test_z` fails a test |
| `scripts/curve_timing.py`, `scripts/curve_timing_verify.py` | **fork-only** | a dependency-free copy of the planner's move timing (move distance as the largest distance group, the vertical speed limits, junction velocities, lookahead, trapezoids) for optimisers that cannot run Klipper.  `curve_timing_verify.py emit` writes a test G-code; batch klippy with `[move_capture]` runs it; `check` diffs every move.  **Re-run it after any upstream lookahead/toolhead change** - it is a copy, so it drifts silently |
| `scripts/bedjoint_calibrate.py` | **fork-only** | offline refit, plan and verify of probe logs (`demo` runs a synthetic end to end) |
| `sim/bed_joint.sim.cfg` | **fork-only** | `BED_JOINT_CALIBRATE` in the Docker sim, with a deliberately off geometry for the fit to find |

Every test above runs standalone with plain Python and no compiler, so
they are usable without Docker; only `test/test_uv_derived.py` wants the
compiled solver (and only when `REQUIRE_C_SOLVER=1`).

### 4.8 Tools

| File | Change | Why |
|------|--------|-----|
| `klippy/kinematics/axis_kinematics.py` (carriages) | `[dual_carriage]` **or** `[dual_carriage <name>]` sections: `dual_carriage_axes` and `dc_rails` are lists where upstream has one axis and one rail, so carriages may share an axis and cover several axes.  `calc_position`, `set_position`, `get_steppers` and the homing dispatch all loop | a third tool on its own gantry needs its own X carriage **and** its own Y; a single scalar axis cannot say that |
| `klippy/kinematics/idex_modes.py` | `DualCarriages` takes `cannot_collide` and `require_safe_dist`: with the latter, a **paired** carriage whose clearance is 0 - stated or derived - is a config error naming `cannot_collide: True` as the way to mean it.  Only `axis_kinematics` passes it, so stock kinematics keep upstream's behaviour.  The active-carriage bookkeeping is keyed by axis rather than indexed into a fixed `[False] * 3`, and the axis letter in two error paths comes from `axis_roster` instead of indexing a literal `'xyz'` | this fork's roster decides how many axes there are and in what order, so a literal index is wrong by construction |
| `klippy/extras/tool_changer.py` | **fork-only**: `[tool_changer]` plus a `[tool <name>]` section per tool.  `carriage` and `park` are **lists**, one entry per axis the tool rides on; every one of them is activated on a change and re-asserted after a home.  Offsets are stored **absolute** against a reference tool and applied as `incoming - outgoing` through `SET_GCODE_OFFSET`'s `*_ADJUST` form.  Carriages are addressed **by name**.  The active tool is state the module holds, reported - never silently corrected - when it disagrees with the selected extruder.  The active tool's carriage is re-asserted on **`homing:home_axes_end`** - not by wrapping the `G28` command, which would miss `REHOME_XY` and lose to `[homing_override]`.  Config-time validation: the carriage and extruder exist, no two tools share an extruder, a shared carriage is parked at one agreed position, no two tools have identical carriages and no tool has two carriages on one axis, the offset has at most one entry per kinematic axis and at least one per axis up to and including the last bed axis (entries past that are zero, so appending an axis to the roster does not invalidate every tool, while a forgotten bed value is refused rather than read as zero; padded tools are named at startup), the bed-axis entries are equal, and the park position is on the carriage's rail | a macro table of relative pairwise offsets needs *N*(*N*-1) entries and drifts when one is wrong; an absolute `SET_GCODE_OFFSET Z=` discards babysteps and `z_tilt` corrections; `SET_DUAL_CARRIAGE CARRIAGE=0\|1` stops resolving once a third carriage exists; homing leaves the carriage it homed last active, so a `G28` mid-print would hand the rest of the file to the wrong nozzle |
| `printers/turn-v4/printer.cfg`, `sim/printer.sim.cfg` | the `T0`/`T1` macros are one line each over `TOOL_CHANGE`; the roster moved into `[tool_changer]`.  **T1's offset is `0, -6, 0.4, 0.4, 0.4`**, from the machine's live `[print_journal] tool_offset_extruder1`; the old macros carried 0.8 | the old value was stale, and the bed entries have to be equal or a tool change tilts the plate |

Two things about a second *gantry* are not settled by any of this, and
are limitations rather than decisions:

- **A clearance of 0 between carriages that can reach each other is
  refused, including by omission.** `get_kin_range` skips its whole
  clearance branch for a falsy `safe_dist`, so 0 is not caution, it is
  the absence of every limit - and upstream derives a missing
  `safe_distance` from how far the two rails' ends differ, which is
  **exactly 0 for two gantries of equal travel**. Leaving the option
  out is therefore what produces no protection, which is why the
  refusal covers the derived case and shows the travel it derived from.
  Same shape as the missing-bed-axis rule: the value that reads as
  harmless is the dangerous one. `cannot_collide: True` is how a pair
  that really cannot meet says so.
- **`[CartesianXY3ZSafety]` does not know a parked carriage exists.**
  Every check works from `move.end_pos` - the active toolhead - and one
  nozzle envelope; the module contains no reference to a carriage. With
  two nozzles on one gantry that was tolerable, because the parked
  carriage sat on the same gantry as the printing one. With a second
  gantry, a whole gantry parks at one end of the Y rail while the other
  prints, and the bed tilts to a steep pitch with A, B and Z near their
  rails. Whether a parked gantry clears the tilted plate is therefore
  **unchecked**, not checked-and-permitted. It needs the machine's
  geometry and a parked-carriage envelope per carriage; the positions
  themselves are available from `idex_modes`
  (`save_dual_carriage_state`'s `carriage_positions`). Every shipped
  config also sets `disable_safety_checks: True`, so nothing is checked
  today in any case.
- **The park sweep is an ordering guarantee, not a clearance one.**
  `TOOL_CHANGE` lifts the bed by `clearance` (one global value,
  default 2 mm) and only then parks, so the order is fixed - the same
  rule as the start sequence, collisions fixed by move order rather
  than by speed. But parking a *gantry* sweeps both its nozzles across
  the part in Y, where parking an X carriage swept one across it in X.
  Whether 2 mm is enough for that is a machine measurement, and
  `clearance` is not per-tool.

Three rules in that module are not preferences:

- **An offset may stop short only after the last bed axis.** Entries for
  axes appended after the bed - a rotary table - are optional, so adding
  one does not invalidate every `[tool ...]` section. A missing *bed*
  entry is refused by name: zero satisfies the equal-bed rule below, so
  `offset: 0, -6` would load, pass every check, and print 0.4 mm off on
  every layer of that tool.
- **The bed-axis offsets of a tool must be equal.** The differences
  between the bed motors *are* the bed's tilt, so unequal entries tilt
  the plate on a tool change instead of lifting it, and every non-planar
  pose after it is wrong. The module refuses them at startup.
- **Re-assert, do not re-home.** The `G28` wrapper only switches the
  carriage; it makes no move. Where the tool has to come back to a
  position as well, that is the caller's job.

`[tool_changer]`'s roster has no size limit, and neither has the
carriage roster: a machine may declare the stock unnamed
`[dual_carriage]` or a `[dual_carriage <name>]` section per carriage,
several on one axis and on more than one axis. A tool then names one
carriage per axis it rides on, so a third tool on its own gantry - its
own X *and* its own Y - is configuration rather than a code change.
`sim/printer.sim.gantry.cfg` is that machine, and it is the only place
the real `idex_modes` wiring runs with more than two carriages.

Three carriages on one axis do **not** all pair with each other. A
`[dual_carriage]` group is a pair that can collide, with
`safe_distance` between them; the first carriage declared on an axis
pairs with that axis's own rail, and any further one is its own group
with no partner, because it rides on a different gantry. Whether it can
reach the others is `safe_distance`'s job, and 0 means it cannot -
upstream's `get_kin_range` already skips the clearance arithmetic for a
falsy `safe_dist`, so no new option was needed. An earlier note here
said `DualCarriages` was already list-shaped and needed no change; that
was wrong for three carriages on one axis, where passing the same rail
as primary twice collides in the `dc_rails` dict keyed by rail name.
Declaring the extra carriage as its own partnerless group avoids that
without touching the dict.

## 5. Intentional behaviour differences from upstream

- Move distance is the largest distance group, not the XYZ euclidean
  distance.  On the Turn machines that is the largest of the XY distance
  and each vertical axis distance.  A stock kinematics is unaffected.
- The extrusion cross-section check (`max_extrude_cross_section`) is
  not enforced. G-code files must declare `M83`/`M82` explicitly; the
  default is upstream's (absolute, M82).
- Probe descents stop at `probe_travel_limit` (default -1.5, never
  below `position_min`), or at `PROBE_TRAVEL_LIMIT=` for one probe.
- After `Z_TILT_ADJUST` the Z, A and B motors sit at different physical
  heights and g-code offsets make them report the same coordinate. The
  offsets are session-only and reset on the next G28.
- The Linux host MCU tolerates 500 ms scheduling slips (simulation only).
- A rotary axis without an `endstop_pin` is reported as homed from
  startup and is skipped by `G28`.
- `RESUME` keeps the g-code offsets changed while paused
  (`[pause_resume] keep_offsets`, default True); stock Klipper restores
  the offsets saved at `PAUSE`.
- The derived bed joint carriages are never homed; their position is
  recomputed from the bed pose, and their configured `position_min` /
  `position_max` are enforced by rejecting the move.

Things that were in the old fork and are **deliberately not** here:
the pre-merge load cell probe snapshot and its MCU protocol, the
"adaptive horizontal_move_z" lift, `PROBE_ACCURACY` average delta, the
`bypass_z_home_together` / `post_homing_z_lift` options, per-axis homing
that swallowed errors, and all debug logging.

## 6. Checklist after rebasing onto a new upstream

1. Grep for new fixed-axis assumptions in Python and decide per hit -
   does it mean the kinematic axes (convert it) or something else
   (leave it)?
   ```
   grep -rnE "\[:3\]|\[3:\]|range\(3\)|'xyz'|\"xyz\"|'XYZ'|'XYZE'|\(0, 1, 2\)|\[0, 1, 2\]|axes_d\[3\]|axes_r\[3\]|pos\[3\]|e_index \+ 3" klippy --include=*.py
   ```
   Known harmless hits: `resonance_tester.py` (moves XYZ and keeps the
   rest), `idex_modes.py`, `generic_cartesian.py`, `kinematic_stepper.py`,
   `bltouch.py` retry loops, `probe_eddy_current.py` matrix maths,
   `temperature_probe.py`, `garbage_collection.py`, `console.py`,
   `hybrid_corexy.py` / `hybrid_corexz.py` (rail indexes, not axes).

   Three hits are inside **modified** files and are deliberate.  Each
   carries a comment at the site saying so; do not "widen" them to the
   roster, because each refers to something other than the axis list:
   - `bed_mesh.py` `MoveSplitter.build_move` measures the move along the
     x/y/z **path** it is slicing, not across the axis roster.  Widening
     it changes where the mesh splits a move.
   - `bed_mesh.py` `get_position` / `move` read x, y and z because the
     mesh is a height over the x/y **surface**.
   - `gcode_arcs.py` requires x, y and z because a `G17`/`G18`/`G19`
     arc **plane** is defined over them; every other kinematic axis is
     interpolated linearly and does come from the roster.
2. Grep for new "Z is the bed" assumptions - anything that adjusts or
   looks up `pos[2]` in a probing or levelling path should go through
   `axis_roster`.
3. Grep C code for new users of `struct coord` that name `.x`, `.y` or
   `.z` where they mean "every axis":
   `grep -rn "start_pos\.\|axes_r\." klippy/chelper`.
4. Check the private APIs the fork hooks: `LookAheadQueue.flush`
   (move_capture), `toolhead.register_lookahead_callback`
   (virtual_sdcard), `gcode_move.base_position/homing_position` (z_tilt),
   `kin.set_probing` (homing), `probe.LookupZSteppers`,
   `idex_modes` calling `kin.update_limits` and
   `kin.home_axis(state, axis_index, rail)`.
5. If upstream changes a C signature that carries coordinates, update
   `klippy/chelper/__init__.py` and every Python caller;
   `grep -rn "trapq_append(\|itersolve_set_position(\|calc_position_from_coord(" klippy`
   lists them.  If upstream adds a kinematics, it needs no changes - it
   simply runs with three axes.
6. Run `./scripts/check_whitespace.sh`.
7. Run section 7.

## 7. Verification

All of this runs in Docker (no toolchain needed on the host).

### 7.1 Upstream regression suite

From the repository root:

```
docker run --rm -v "$PWD:/klipper:ro" -v "$PWD/../klipper-verify:/out" python:3.11-slim \
    bash -c "tr -d '\r' < /klipper/sim/run-regression.sh > /tmp/r.sh && bash /tmp/r.sh /klipper /out"
```

`sim/run-regression.sh` installs gcc and gcc-avr, copies the tree,
builds the AVR and Linux MCU dictionaries, builds the C helper, and runs
every upstream regression test whose dictionary is available (34 tests).
Expected result: `All 34 test cases passed`.

This is the check that the axis roster generalisation did not change
upstream behaviour: those configs all run with three kinematic axes.

### 7.2 The machine flavours

`sim/verify-axes.sh` builds once and exercises every flavour, then adds
two targeted checks that the flavour runs cannot make on their own: that
`Z_TILT_ADJUST` applies the correction the probed bed calls for, and that
the rotary axis really travels rather than merely being accepted:

```
docker compose -f docker-compose.sim.yml run --rm \
    --entrypoint /klipper/sim/verify-axes.sh klipper-sim
```

It runs the unit tests (`test/test_axis_motion.py` for the roster,
distance groups, move checking, the rotary modes and the homing order;
`test/test_tool_changer.py` for tool changes;
`test/test_bed_transforms.py` for the bed-adjusting g-code transforms,
which have no upstream test of their own; `test/test_safety_checks.py`
for `[CartesianXY3ZSafety]`'s move gate, which the batch stages cannot
cover because they run with the checks disabled, as the machine does;
`test/test_uv_derived.py` for the derived carriage equations against the
vendored reference solver, with the compiled C solver required), then
boots klippy in batch mode against `sim/printer.sim.cfg`,
`sim/printer.sim.uvderived.cfg` and `sim/printer.sim.rotary.cfg`.
The first two run the *same* g-code, which is the point: adding the
derived carriages must not change the g-code.

Stages 7 and 8 are the two targeted checks.  Stage 7 runs
`sim/printer.sim.ztilt.cfg`, which has no `[probe]`, so the trigger
heights come from `gcode/ztilt_sign_check.gcode` and the correct
correction is therefore known before the run: Z and A down by 0.267, B up
by 0.533.  Inverting the sign in `z_tilt.py` flips all three and the stage
fails, which has been checked by actually inverting it.  Note what the
stage does *not* assert: a static g-code file states its own trigger
heights, so the second pass reporting a level bed proves nothing about
whether the first pass levelled it.  The magnitude and sign are the
evidence; the second pass is only asserted to be stable.

Stage 9 drives real tool changes against `sim/printer.sim.cfg` with
`gcode/tool_change_check.gcode`, and asserts the three `tool_changer:`
lines it must leave in `klippy.log` - the measured offsets, the named
carriages, and exactly one carriage restore after the mid-file `G28`.
`test/test_tool_changer.py` checks the same logic against fakes; this
stage checks it against the real carriages, rails and travel limits.

Stage 8 exists because `gcode/rotary_smoke.gcode` returns R to zero, so
its final position is zero whether or not R ever moved.
`gcode/rotary_travel_check.gcode` finishes at 45 degrees instead.  Note
also that in batch mode the `stepper:` and `mcu:` lines of `GET_POSITION`
report the *homed* positions for every axis, because the simulated MCU
never steps the queued moves out; the `toolhead:` line is the one that
shows what was planned.  Reading the stepper line as "the axis did not
move" is a mistake this fork has already made once.

The unit tests also run standalone with plain Python, no compiler:

```
python test/test_axis_motion.py
python test/test_bed_transforms.py
python test/test_z_tilt.py
python test/test_z_tilt_command.py
python test/test_safety_checks.py
python test/test_uv_derived.py
python test/test_tool_changer.py
```

The two batch stages above need the container, because they need a
compiled MCU dictionary.  `test/test_z_tilt_command.py` covers the same
levelling path without one, so it is the check to run when the container
is unavailable.

`test/test_z_tilt_command.py` is worth singling out: it runs the real
`Z_TILT_ADJUST` command against a simulated bed without needing a
compiler or a printer, because nothing on that path touches the compiled
motion core.  Levelling the wrong way round does not fail loudly on a
machine, so this is the cheapest gate that would catch it.

### 7.3 Differential motion check

For a motion-level comparison against a previous version, run both trees
in batch mode against the same g-code with `[move_capture]` enabled and
diff the JSONL output with `sim/compare_moves.py`:

```
python sim/compare_moves.py baseline.jsonl candidate.jsonl
```

Identical positions and extrusion per move are expected, and velocity
differences should be explainable.  Note that `klippy -i` reads the file
in 4096-byte chunks and cannot decode multi-byte UTF-8 characters split
across a chunk; use ASCII-only g-code for batch runs.

`gcode/bed_pose_smoke.gcode` exercises the bed pose on any flavour and
`gcode/rotary_smoke.gcode` exercises the rotary axis.

### 7.4 On the machine

Finally verify on the machine: `G28`, `PROBE_ACCURACY`, `Z_TILT_ADJUST`
followed by a second `Z_TILT_ADJUST` (should converge), and a short
print.  With the derived carriages fitted, also compare `travel_check`
and `homing_mode` settings against each other before choosing.
