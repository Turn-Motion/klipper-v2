# Turn multi-axis kinematics

**Software architecture document**

| | |
|---|---|
| Status | Draft |
| Owner | Turn-Motion firmware |
| Last updated | 17 September 2026 |
| Applies to | `cartesianxy3z`, `cartesianxy3zr`, and the optional derived bed joint carriages |
| Baseline | Klipper3d/klipper @ `2d7717e3` |
| Related | [Turn_Kinematics_Architecture.pdf](Turn_Kinematics_Architecture.pdf) (same material with diagrams), [FORK_CHANGES.md](../FORK_CHANGES.md) (maintenance ledger) |

## Purpose and scope

This document describes the motion architecture of the Turn Klipper fork:
how many kinematic axes a printer has, which component decides that, and
how the host software is written so the answer can differ between
machines. It is the reference for changes to motion, homing, probing and
g-code handling, and for configuring a machine against them.

### Why the fork is based on current upstream

The previous fork was based on Klipper from April 2025. Upstream moved 705
commits beyond it, rewriting the lookahead queue and moving step generation
into a new `motion_queuing` module. The fork's `toolhead.py` was by then an
old upstream file carrying five-axis edits; it could not be rebased
mechanically and was re-ported by hand onto current upstream.

Rebasing onto upstream is therefore an architectural constraint rather than
housekeeping:

- **Divergence compounds.** Upstream restructures the motion path every few
  releases. A fork that carries edits inside those files pays for each
  restructuring it skipped, and eventually cannot rebase at all.
- **Upstream's tests apply to this code.** Because the stock kinematics
  still run through this motion core, upstream's own regression
  configurations exercise it rather than bypassing it.
- **Fixes and hardware support arrive without work**, provided the fork is
  a small stack on top rather than a snapshot beside.
- **Changes can be proposed upstream.** That is the only route by which the
  fork's footprint shrinks instead of growing.

### Why the axis count is generalised rather than raised

Three machines are in scope: a gantry over a three-motor bed, the same bed
with derived horizontal joint carriages, and the same machine with a rotary
axis. Raising the hard-coded three to five, and then to six, makes each
machine a separate sweep through the motion core, and the variants cannot
be combined because each owns its own copy of that core.

Generalising instead puts the machine-specific part in a declaration and
leaves the shared part upstream-shaped, working for three axes as well as
for six. One repository, one build and one firmware serve every machine,
and the machine's `printer.cfg` selects between them. Stock Klipper
kinematics keep
running from the same build, which is what makes the point above about
upstream's tests true.

### Scope

**In scope.** The axis roster and the interfaces built on it, the
kinematics engine and the machine variants it serves, the runtime path a
move takes, the configuration surface of each variant, and the conventions
that keep the fork rebaseable.

**Out of scope.** The MCU firmware, the serial protocol and step
compression, none of which this architecture changes. Upstream Klipper's
own kinematics, which continue to work unmodified. Machine mechanics and
electrical design.

## 1. The one idea

Upstream Klipper plans exactly three kinematic axes - x, y and z -
followed by the extruder and any "extra axes". That `3` is written into
the motion core, the g-code layer, the homing code and roughly twenty
other modules.

This fork removes the number. **The kinematics class owns the axis
roster and everything else reads it.**

```
index:   0   1   2  ...  K-1    K       K+1 ...
axis:    <the kinematics' axis letters>  e    extra axes
```

A kinematics publishes `axis_names`, one lower-case letter per axis, in
order. One that publishes nothing gets upstream's `"xyz"`, so every
stock kinematics runs at three axes with upstream's behaviour. The
extruder sits at index `K = len(axis_names)`.

| kinematics       | roster   | axes | extruder index |
|------------------|----------|------|----------------|
| `cartesianxy3z`  | `xyzab`  | 5    | 5              |
| `cartesianxy3zr` | `xyzabr` | 6    | 6              |
| `cartesian`, `corexy`, `delta`, ... | `xyz` | 3 | 3 |

Nothing in the host code may write a literal axis index. Ask instead:

```python
toolhead.get_axis_names()      # "xyzab"
toolhead.get_axis_count()      # 5
toolhead.get_extruder_index()  # 5
```

## 2. Machines

The Turn V2 is a cartesian gantry over a bed carried by **three**
independent vertical motors: Z at the front, A and B at the rear. All
three are first-class kinematic axes - planned in the same trapezoid as
X and Y, part of the move distance, homed through the normal homing
module, stepped from the same motion queue. They are deliberately *not*
upstream "extra axes", which cannot be homed by `G28`, are excluded from
the move distance, and force a full stop around a move that only tilts
the bed.

Three flavours exist today:

| Flavour | What it adds |
|---|---|
| `cartesianxy3z` | the baseline: X, Y and the three bed motors |
| `cartesianxy3z` + `[bed_joint_carriages]` | two horizontal bed-joint slides (U and V), *derived* from the bed pose rather than commanded |
| `cartesianxy3zr` | the baseline plus a rotary axis R, in degrees |

`[bed_joint_carriages]` is an optional section, so it combines with
either flavour.

## 3. Architecture

```
   G-code
     |
     v
   gcode_move  --- axis map, positions and every axis-naming
     |              command are built from the roster
     v
   move transforms   (bed_mesh, bed_tilt, z_thermal_adjust,
     |                exclude_object, ...)
     v
   ToolHead.move()  ->  Move + LookAheadQueue
     |
     v
   kin.check_move()   range checks, per-group speed limits
     |
     v
   trapq (C)          one motion queue, KIN_AXES coordinates
     |
     v
   itersolve          one solver callback per stepper
```

### The core

- **`klippy/toolhead.py`** reads the roster once the kinematics is
  loaded (`_setup_axes`), sizes the position tuple, and publishes
  `get_axis_names()`, `get_axis_count()` and `get_extruder_index()`.
- **`klippy/gcode.py`** holds one `Coord` class that is re-shaped in
  place when the roster is known, giving it one attribute per axis
  letter plus `e`. It must stay a single class object: config sections
  load before the toolhead, so modules capture a reference to it before
  the roster exists.
- **`klippy/axis_roster.py`** (fork-only) answers the machine-shaped
  questions - which axes carry the bed, which steppers those are, which
  steppers are derived rather than commanded, and the helpers that move
  a whole bed by a delta or to a height. Probing and bed levelling go
  through it instead of assuming Z.
- **`klippy/chelper/`** carries up to `KIN_AXES` (8) axes in
  `struct coord` as an array. `trapq_append`, `trapq_set_position`,
  `itersolve_set_position` and `itersolve_calc_position_from_coord` all
  take a count and an array.

### Move distance

Upstream measures a move by the euclidean distance over x, y and z. A
kinematics may instead publish `distance_groups`, a list of axis-index
tuples. Each group contributes the euclidean norm of its axes, and the
move distance is the **largest** group - so axes in different groups
each get the whole move time instead of sharing it.

- One group over every axis reproduces upstream exactly, and is the
  default.
- The Turn machines use `[(0,1), (2,), (3,), (4,)]`: the gantry in one
  group, each bed motor in its own. A move that lifts the bed 10 mm
  while traversing 100 mm in XY is as slow as the *slower* of those two,
  not as slow as their combination.
- An axis in **no** group is carried along and never lengthens a move.
  When it is the only axis moving, the largest single axis distance is
  the fallback, so it still moves and is still limited. This is what a
  `slaved` rotary axis does.

### The kinematics engine

`klippy/kinematics/axis_kinematics.py` is the engine; a flavour module
declares a roster and nothing else.

```python
# klippy/kinematics/cartesianxy3z.py
from . import axis_kinematics as ak

AXES = [ak.AxisDef('x', ak.PLANAR), ak.AxisDef('y', ak.PLANAR),
        ak.AxisDef('z', ak.VERTICAL), ak.AxisDef('a', ak.VERTICAL),
        ak.AxisDef('b', ak.VERTICAL)]

def load_kinematics(toolhead, config):
    return ak.AxisKinematics(toolhead, config, AXES,
                             kin_name='cartesianxy3z', bed_safety=True)
```

An `AxisDef` is a letter, a motion group and (optionally) a config
section name, defaulting to `stepper_<letter>`. The three motion groups:

| Group | Limits | Distance | Homing |
|---|---|---|---|
| `PLANAR` | `max_velocity` / `max_accel` | all planar axes in one euclidean group | individually, after the bed |
| `VERTICAL` | `max_z_velocity` / `max_z_accel` | one group each | coordinated fast approach of all of them, then individually; these are the bed axes |
| `ROTARY` | `max_<letter>_velocity` / `max_<letter>_accel` | one group each, or none if slaved | only if it has an endstop |

The engine builds the rails, homes, range-checks, and limits speed and
acceleration so that the group needing the most time sets the duration
of the move. An axis configured without an `endstop_pin` gets a
`BareAxisRail`: usable over its configured range from startup, skipped
by `G28`.

### Derived steppers

`klippy/kinematics/bed_joint_carriages.py` implements the U and V
slides. The bed is a rigid plate on three ball joints; as it tilts, the
A and B joints slide horizontally by an amount that plate rigidity fixes
completely. So U and V are **not** degrees of freedom. They are modelled
the way delta towers are - a stepper with a non-trivial position
function, solved in C by `kin_bedjoint.c` - rather than as g-code axes.

The consequences are the point of the design:

- G-code is unchanged. There is no U or V word, and the same file runs
  with or without the carriages fitted.
- The carriages follow every bed transform (z_tilt, `SET_GCODE_OFFSET`,
  bed_mesh, probe lifts) automatically, because they are recomputed from
  whatever the bed axes actually are.
- Homing them is unnecessary: `set_position` re-derives them.

They are excluded from the bed stepper set, so z_tilt and probing never
mistake them for bed motors.

## 4. Configuration

Each real machine keeps its config in a folder of its own under
[`printers/`](../printers/) - `printers/turn-v4/printer.cfg` and the
files it includes. Those are reference copies of what is on the Pi, so a
difference between the two is a bug in one of them. The worked examples
in [`config/`](../config/) show how to configure a *flavour* rather than
a machine, and the profiles in [`sim/`](../sim/) are there to be run in a
container with no hardware attached. `printers/README.md` states the
convention and how to add the next machine.

### Baseline: `cartesianxy3z`

```ini
[printer]
kinematics: cartesianxy3z
max_velocity: 100
max_accel: 3000
max_z_velocity: 8.4       # shared by Z, A and B
max_z_accel: 300

[stepper_x]               # and stepper_y, stepper_z, stepper_a, stepper_b
...
```

`max_z_velocity` and `max_z_accel` live on `[printer]` in this fork, not
on the kinematics section, and apply to every vertical axis.
`[dual_carriage]` works as upstream, on X or Y.

Full example: [config/example-cartesianxy3z-full.cfg](../config/example-cartesianxy3z-full.cfg).
The production machine is [config/example-Turn-V2.cfg](../config/example-Turn-V2.cfg).

### Rotary axis: `cartesianxy3zr`

```ini
[printer]
kinematics: cartesianxy3zr
max_r_velocity: 90        # degrees/s
max_r_accel: 800          # degrees/s^2

[stepper_r]
step_pin: PXX
dir_pin: !PXX
enable_pin: !PXX
microsteps: 16
rotation_distance: 360    # with gear_ratio, one G-code unit = one degree
gear_ratio: 6:1
position_min: -100000
position_max: 100000
motion_mode: coordinated
```

Degrees come from the config, not from code: `rotation_distance: 360`
with a `gear_ratio` makes one G-code unit one degree. The limit option
names follow the axis letter, so an axis named `c` would use
`max_c_velocity`.

Two choices, both configurable:

| Option | Values | Effect |
|---|---|---|
| `endstop_pin` on `[stepper_r]` | present / absent | Present: `G28` homes R like any axis, and `position_endstop`, `homing_speed` and the rest apply. Absent: R has no home reference, is usable over its range from startup, is skipped by `G28`, and `SET_KINEMATIC_POSITION R=<angle>` redefines its zero. |
| `motion_mode` on `[stepper_r]` | `coordinated` (default) / `slaved` | `coordinated`: R has its own share of the move time, so a combined move is as slow as its slowest part. `slaved`: the linear axes carry R along and it never lengthens a combined move. R moving on its own works in both modes, and is held to `max_r_velocity` / `max_r_accel` in both. |

**The rotary angle and the bed measurements.** The bed-joint model is a
function of the three lifts alone, so a rotary axis changes which physical
points of the plate a planned spot lands on without changing anything the
fit can see. `BED_JOINT_CALIBRATE` and `BED_JOINT_VERIFY` therefore refuse
to start until every kinematic axis is referenced and R is at zero, and
they record R alongside the touches so two runs can be compared. `FORCE=1`
overrides the angle check. With no `endstop_pin`, R is referenced by
`SET_KINEMATIC_POSITION R=0` rather than by `G28`, which skips it.

Example: [config/example-cartesianxy3zr.cfg](../config/example-cartesianxy3zr.cfg).

```gcode
G1 R90            ; turn 90 degrees
G1 X100 R45       ; rotate and translate together
```

### Derived bed-joint carriages

Add to either flavour:

```ini
[bed_joint_carriages]
a_joint_home_x: -23       # world X of each ball joint with the bed level
b_joint_home_x: 623
travel_check: sampled
homing_mode: detached
#max_velocity: 8.4        # defaults to max_z_velocity
#max_accel: 300           # defaults to max_z_accel
#carriages: stepper_u, stepper_v

[stepper_u]
...
position_min: -120        # REQUIRED - see below
position_max: 120

[stepper_v]
...
position_min: -120
position_max: 120
```

`position_min` and `position_max` are required deliberately. The
carriages have no endstop and no encoder, so that range is the only
thing standing between a commanded bed pose and a ball joint being
driven off the end of its rail by the bed actuators. Zero is the
level-bed home position.

Two behaviours are selectable so both can be measured on the machine:

| Option | Values | Effect |
|---|---|---|
| `travel_check` | `sampled` (default) / `endpoints` | The carriage position is nonlinear in the bed pose. `sampled` evaluates the carriage path along the move, which catches a move whose two endpoints are in range but whose middle is not, and finds the true peak rate - at the end of a long roll sweep that is about twice the chord average. `endpoints` evaluates only the two ends, which is cheaper. |
| `homing_mode` | `detached` (default) / `attached` | Klipper homes by first forcing the start position well beyond the axis range, which for a single bed motor is a pose the rigid plate cannot occupy. `detached` takes the carriages off the motion queue for the duration; the plate back-drives them mechanically and they are re-derived from the true pose afterwards, emitting no steps. `attached` leaves them on the queue, following the commanded pose through the homing moves. |

Example: [config/example-bed-joint-carriages.cfg](../config/example-bed-joint-carriages.cfg).

### Bed geometry safety checks

Both flavours run a bed-joint clearance model that rejects a move which
would collide the extruder with the bed frame. It is **on by default** -
no config section is needed, and the built-in geometry defaults apply.
Add `[CartesianXY3ZSafety]` to override the geometry, or to switch the
checks off with `disable_safety_checks: True`. It adds the
`CHECK_CARTESIANXY3Z_SAFETY` and `PREVIEW_MOVE` commands.

One option is worth naming, because its default is deliberately loose:
while Z sits off the midpoint of A and B, `|A - B|` may not exceed
`max_ab_discrepancy` (default 300 mm). The default is that large because
the bed-joint calibration rolls the plate to +-15 degrees, which reaches
`|A - B|` of about 167 mm; a machine that never runs the calibration can
set it far lower.

The checks are suspended while homing and probing, because the end
position of such a move is a travel limit rather than a point the bed
will actually reach.

Note that the machine configs in this tree - `printer.cfg` and every
`sim/printer.sim*.cfg` - ship with `disable_safety_checks: True`, so the
module parses its geometry and then passes every move. Nothing in a sim
run or a print therefore exercises it. `test/test_safety_checks.py` is
what does: it drives `check_move` directly against `printer.cfg`'s own
values and pins what each check admits and refuses, including that
`max_ab_discrepancy` admits the calibration's +-15 degree poses at 300
mm and refuses them at the old 15. Run it before switching the checks
on, to see what they will permit.

### Tools

A machine with more than one nozzle declares its tools in
`[tool_changer]` and one `[tool <name>]` section each, rather than in a
pair of hand-written `T0`/`T1` macros:

```
[tool_changer]
reference: T0            # the tool the offsets are measured from
clearance: 2.0           # bed drops this far before a carriage moves
clearance_speed: 16.7
park_speed: 33.3

[tool T0]
carriage: x              # rail name, as SET_DUAL_CARRIAGE takes it
extruder: extruder
park: -32.0              # where this carriage waits while idle
offset: 0, 0, 0, 0, 0    # per kinematic axis; see the padding rule
retract_length: 2        # optional, needs [firmware_retraction]
retract_speed: 20
unretract_extra_length: 0
unretract_speed: 10
```

`TOOL_CHANGE TOOL=<name>` performs a change; the `T0`/`T1` macros are
one line each and call it. `TOOL_LIST` prints the roster, and
`printer.tool_changer` reports it in status.

A tool on its own gantry has a carriage on more than one axis - its own
X *and* its own Y - so `carriage` and `park` are lists, in the same
order. Each extra carriage is a `[dual_carriage <name>]` section, and
`safe_distance` states whether it can reach the others on its axis:

```
[dual_carriage x1]       # second nozzle on gantry 1
axis: x
safe_distance: 50        # shares the gantry with stepper_x: can collide

[dual_carriage x2]       # gantry 2's X
axis: x
safe_distance: 0         # a different gantry: cannot collide in X

[dual_carriage y2]       # gantry 2's Y
axis: y
safe_distance: 20        # the two gantries share the Y rail

[tool T1]
carriage: dual_carriage, y    # T0 and T1 share gantry 1's Y
park: 654.5, -95.0

[tool T2]
carriage: x2, y2              # a whole second gantry
park: -33.0, 279.0
```

A clearance of 0 is refused for a *paired* carriage - one sharing an
axis rail with the carriage it was declared against - because
`get_kin_range` skips its whole clearance branch for a falsy value, so
0 silently removes every limit that stops one driving into the other.
Omitting `safe_distance` is refused on the same grounds when it derives
to 0: upstream computes a missing value from how far the two rails'
ends differ, which is sound for an IDEX pair offset along the rail and
is exactly 0 for two gantries with the same travel. A pair that
genuinely cannot meet says so with `cannot_collide: True`. A carriage
in a group of its own - gantry 2's X against gantry 1's - already says
it by being in one, and keeps 0 as its correct meaning. This strictness
is the fork's: stock kinematics call `DualCarriages` without it and
behave exactly as upstream does.

Two tools **may** share a carriage - two nozzles on one gantry share
that gantry's Y - and then they have to agree on where it parks, or
selecting a third tool would move the same carriage to two places.
`[tool_changer]` refuses a disagreement, refuses two tools whose
carriages are identical (nothing would tell them apart), and refuses one
tool with two carriages on the same axis. Selecting a tool never parks a
carriage the incoming tool itself rides on: that would drag the gantry
it is arriving on.

Four decisions in that config are worth stating, because a macro
written the obvious way gets each of them wrong:

**Offsets are absolute and applied as a difference.** Each tool's
`offset` is measured against the reference tool. A change applies
`incoming - outgoing` through `SET_GCODE_OFFSET`'s `*_ADJUST` form, so
babystepping, `Z_TILT_ADJUST`'s corrections and anything else already in
the offset survive it - an absolute `SET_GCODE_OFFSET Z=<n>` would
discard all of them. It also means one row per tool instead of a table
of pairwise adjustments, which grows as *N*(*N*-1) and drifts the moment
one entry is wrong.

**An offset may stop short only after the last bed axis.** A tool's
nozzle sits at an offset in the axes that carry it, so an axis appended
to the roster later - a rotary table, say - is not somewhere the nozzle
"is", and adding one must not invalidate every `[tool ...]` section.
Entries past the last bed axis are therefore optional and read as zero,
and every tool whose offset was padded is named once at startup, with
the axes that were filled in, on the console and in `klippy.log`.

A *bed* axis left off is refused outright, naming the missing axes. It
has to be: zero satisfies the equal-bed rule below, so `offset: 0, -6`
on a five-axis machine would load, pass every check, and then print
0.4 mm off on every layer of that tool. On a fibre tool that is the
difference between pressed in and floating. The only safe reading of a
missing bed value is that the operator forgot it, so startup says so and
stops.

**The bed offsets of a tool must be equal.** The differences between the
bed motors *are* the bed's tilt, not a nozzle height, so unequal entries
would tilt the plate on a tool change and wreck every non-planar pose.
`[tool_changer]` refuses them at startup.

**Carriages are named, never numbered.** `SET_DUAL_CARRIAGE
CARRIAGE=0|1` only resolves on a machine with exactly two carriages, so
a numbered macro stops working on the day a third tool is fitted.

The change sequence is: wait for the queue to drain, lift the bed away
from the nozzles by `clearance` (every bed motor by the same delta, so a
tilt correction is carried rather than levelled out, and skipped if
there is no headroom left), park every other carriage on the same axis
at its own `park`, make the target's carriage the axis, and then - only
if the extruder actually differs - disable the other extruders'
steppers, `ACTIVATE_EXTRUDER`, `G92 E0` and `SET_RETRACTION`. The
carriage is asserted on *every* change, including a change to the tool
that is already loaded: that is what repairs the state after a `G28` or
a hand-typed `SET_DUAL_CARRIAGE`.

The active tool is state the module holds, not something inferred from
whichever extruder is selected. The two can disagree - a bare
`ACTIVATE_EXTRUDER` moves one without the other - and the offset
arithmetic has to follow the tool. A disagreement is reported, never
silently corrected.

The module also re-asserts **every** carriage of the active tool after
each home,
because homing leaves the carriage it homed last active on each axis it
homed; without that, a `G28` mid-print hands the rest of the file to the
wrong nozzle. Homing one axis knocks a two-axis tool off only that axis,
so the check is on all of its carriages, not the first. It
listens for `homing:home_axes_end`, which `PrinterHoming.home_axes()`
sends, rather than wrapping the `G28` command. Wrapping the command
would miss two things: `REHOME_XY` and anything else that re-homes
mid-print goes through `home_axes()` and never reaches the command, and
a machine with `[homing_override]` replaces the command outright.
`home_axes()` is the one place all of those meet. The earlier
per-rail-group event, `homing:home_rails_end`, is not usable for this -
it fires mid-home, once per group, so a later group would undo whatever
a handler did.

Every change writes one line to `klippy.log`, so a field log says which
nozzle printed which part of a file.

### Client macros

Mainsail and Fluidd drive the printer through a fixed set of macro names
- `PAUSE`, `RESUME`, `CANCEL_PRINT`, `_TOOLHEAD_PARK_PAUSE_CANCEL`,
`_CLIENT_LINEAR_MOVE`, `_CLIENT_RETRACT`, `_CLIENT_EXTRUDE` - and ship
their own definitions in `mainsail.cfg`. Those definitions know four
g-code letters: X, Y, Z and E. On these machines that is wrong twice
over.

The first way is quiet. `_CLIENT_LINEAR_MOVE` builds its move from the
letters it knows, so a jog button for A, B or R emits a bare `G1 F...`
and nothing moves, with no error anywhere.

The second way is not quiet, it is dangerous. The stock pause park lifts
Z on its own. On a bed carried by three screws the *difference* between
the bed motors is the bed's tilt, so moving one of them does not raise
the bed - it rotates the plate about the other two, into whatever is
being printed.

`config/turn-client-macros.cfg` replaces the whole set. It is included
after `mainsail.cfg`, which works because Klipper parses with
`strict=False`: a second `[gcode_macro PAUSE]` replaces the first instead
of erroring, and the last definition wins. Three properties are worth
knowing:

- **It names no axis.** The bed roster comes from
  `printer.toolhead.bed_axes` and the g-code letters from
  `printer.gcode_move.axis_map`, so the same file serves `xyzab`,
  `xyzabr` and a single-screw cartesian. `bed_axes` exists for exactly
  this: Jinja cannot call `axis_roster`, so the kinematics publishes the
  letters instead.

  A klippy older than that status key reports nothing, and the macros
  then refuse to move the bed rather than risk tilting it - safe, but it
  leaves the machine without a working `PAUSE`. For that case
  `_TURN_CLIENT`'s `variable_bed_axes` lets the *machine config* declare
  its own letters (`zab` on a three-screw bed). The status key still
  wins wherever it exists, so the declaration is inert on an updated
  build and can be left in place. With neither source the bed moves
  raise and name both ways out; a letter that is not an axis on this
  machine raises before anything moves. Stage 12 of `sim/verify-axes.sh`
  runs the whole pause/resume/jog sequence against a copy of klippy with
  the key removed and requires all eleven positions to match the real
  build's.
- **Every bed move is one delta on every bed axis**, clamped to the room
  the tightest of them has left. A bed near the end of its travel gets a
  shorter move, never a tilt. The clamp is computed in g-code
  coordinates - `axis_maximum` is kinematic, so the current
  `homing_origin` is subtracted first; mixing the two puts a park
  outside the rails.
- **Nothing is invented.** `variable_bed_away` states which way the bed
  coordinate runs and has no safe default to fall back on, so a machine
  states it and checks it. With `park_x`/`park_y` unset the toolhead is
  left where it stands rather than sent to a guessed corner.

A machine whose tools part with their filament in some particular way
overrides `_TURN_PAUSE_FILAMENT` and `_TURN_RESUME_FILAMENT` rather than
the pause itself. The default pair retract and unretract through
`_CLIENT_EXTRUDE`, which sets `M83` first: Klipper leaves absolute
extrusion **on** by default, so a retract written as a bare `G1 E-1`
travels to E=-1, which part-way through a print is metres of filament.

`printers/turn-rot/printer.cfg` includes the shared file.
`printers/turn-v4/printer.cfg` still carries its own copy - it has
per-tool filament handling and a line-seek resume that the shared file
leaves to the hooks - so a change to pause behaviour currently has to be
made in both.

## 5. What changes for the operator

| Area | Difference from upstream |
|---|---|
| `G1` | Accepts a word per kinematic axis: `G1 X10 Y10 Z5 A5 B5` (and `R45` on the rotary flavour). Same for `G92`, `SET_GCODE_OFFSET`, `G2`/`G3`. |
| `M114`, `GET_POSITION` | Report every axis in the roster. |
| `SET_VELOCITY_LIMIT` | Adds `Z_VELOCITY=` and `Z_ACCEL=` for the shared vertical limits. |
| `SET_KINEMATIC_POSITION` | Takes a parameter per axis; `SET_HOMED` / `CLEAR_HOMED` follow the roster. |
| `G28` | Homes the bed axes first (coordinated fast approach, then each individually), then X and Y, then anything else with an endstop. On a multi-tool machine it then restores the active tool's carriage. |
| `Z_TILT_ADJUST` | Corrects the three bed motors in one coordinated move and applies session g-code offsets so they all report the same coordinate. Offsets reset on the next `G28`. |
| Probing | Lifts and descents move every bed motor by the same delta, so a tilt correction survives them. `probe_travel_limit` (default `max(-1.5, position_min)`) bounds a descent. |
| Extrusion | `max_extrude_cross_section` is **not enforced**, only logged: the move distance includes bed travel, so the ratio is not meaningful on this machine. |
| Status | `toolhead.position`, `axis_minimum` and `axis_maximum` carry every axis; `homed_axes` uses the roster letters, and `bed_axes` gives the vertical ones so a macro can move the bed without naming it. With the carriages fitted, `bed_joint_carriages` reports their positions. |
| Tools | `TOOL_CHANGE TOOL=<name>` and `TOOL_LIST` on a machine with `[tool_changer]`; `T0`/`T1` are one-line macros over them. |

## 6. Known limitations

**Some upstream probing helpers still move the z axis alone.** A bed on
several motors is raised by moving all of them together, so a helper that
commands only z tips the plate rather than lifting it. The paths this fork
uses go through `axis_roster.bed_lift_coord`, but `probe_eddy_current.py`
and `temperature_probe.py` do not, and neither is used on the current
machine. Anything enabling them needs the same treatment.

**`SET_GCODE_OFFSET Z=` moves one motor of several.** A z-only offset tips
the bed, which is what a babystep control sends. Macros work around it by
naming every bed axis. Propagating a z offset to the other bed axes at the
`gcode_move` level would fix babystepping, propagating only to axes the
command did not name so that macros setting all of them stay correct.

**One extra carriage per axis.** `[tool_changer]` addresses carriages by
name and parks every other carriage sharing an axis, so its own roster
has no limit. The kinematics underneath still take a single
`[dual_carriage]` section, so two tools per axis is the most that can be
configured today. A third needs the carriage roster in
`axis_kinematics.py` generalised the way `generic_cartesian.py` already
loads its `[carriage ...]` sections; `idex_modes.DualCarriages` is
already list-shaped and needs no change.

## 7. Extending it

**A new machine flavour.** Add a module in `klippy/kinematics/` with an
`AXES` list and a `load_kinematics` that calls `AxisKinematics`. Do not
subclass an existing flavour, and add a worked example in `config/`.

**A new derived stepper.** Write a C solver in `klippy/chelper/` that
reads the axes it depends on from `move_get_coord()`, register it in
`chelper/__init__.py`, and add a feature module in the shape of
`bed_joint_carriages.py`: allocate the steppers, re-derive them in
`set_position`, range-check and rate-limit them in `check_move`, and
report them through `get_derived_steppers()` so probing and levelling
ignore them.

**A new axis on an existing flavour.** Add an `AxisDef`. If it needs
limits of its own, it is a `ROTARY`-style group; if it moves with the
bed, it is `VERTICAL` and it becomes a bed axis automatically.
