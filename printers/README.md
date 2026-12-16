# Machine configs, one folder per printer

Every printer this fork runs gets its own folder here, holding the
`printer.cfg` that machine boots from and any file it includes:

```
printers/
  turn-v4/
    printer.cfg      the machine
    uv.cfg           the derived U/V bed joint carriages and their board
  turn-rot/
    printer.cfg      the machine
```

The folder is the unit, not the file. A machine's config is never one
file - it pulls in a board overlay, a probe config, Mainsail's macros -
and keeping those together is what makes a config readable, diffable
against the Pi, and safe to copy to a second machine of the same kind.

## What belongs here, and what does not

**Here:** configs for real machines, with real serials, real endstop
positions and the values that machine is actually running. These are
reference copies of what is on the Pi, so a change on the machine is
expected to land here as a commit, and a difference between the two is
a bug in one of them.

**Not here:** the worked examples under [`config/`](../config/), which
show how to configure a *flavour* rather than a machine, and the
simulator profiles under [`sim/`](../sim/), which exist to be run in a
container with no hardware attached.

## Files the Pi has and this repo does not

A machine config includes files that are not fork code and are not
tracked here - `mainsail.cfg` comes with Mainsail, and `probe.cfg`
carries probe settings that are calibrated per machine. The `[include]`
lines stay in `printer.cfg`, so the folder is not loadable as it stands;
it is the fork's half of the machine's config, not the whole of it.

One include *is* fork code:
[`config/turn-client-macros.cfg`](../config/turn-client-macros.cfg),
which replaces the PAUSE / RESUME / CANCEL_PRINT / `_CLIENT_*` macros
`mainsail.cfg` installs. Klipper resolves an `[include]` relative to the
file that wrote it, and on the Pi `printer.cfg` sits in
`~/printer_data/config/`, so the file has to be **copied next to it** and
included by its bare name:

```
cp config/turn-client-macros.cfg ~/printer_data/config/
```

It must come **after** `[include mainsail.cfg]`. Klipper's config parser
runs with `strict=False`, so a second `[gcode_macro PAUSE]` replaces the
first rather than erroring, and the last definition is the one that
runs.

## Adding a printer

Make the folder, put its `printer.cfg` in it, and add a row to the table
above. If the new machine is a variant of one that is already here -
same frame, one axis added - prefer a thin config that includes the
other one and overrides only what differs, the way
[`config/rotary-axis.cfg`](../config/rotary-axis.cfg) and
[`sim/printer.sim.rotary.cfg`](../sim/printer.sim.rotary.cfg) do.
Klipper applies include overrides linearly, so the last word wins and
the base config needs no edit.

## Turn V4

`turn-v4/` has **no third tool**. The machine has one - a second gantry
with its own X and its own Y - and the firmware can now express it
(`[dual_carriage <name>]` sections and a list-valued `carriage`), but
three of its numbers have not been measured: T2's offset from T0, the
mechanical clearance between the two gantries, and whether the parked
gantries clear a tilted bed. `sim/printer.sim.gantry.cfg` is that
machine with invented values, for the test gate only; it says so in its
own header. Nothing goes in here until the machine is measured, because
a placeholder in this folder is a placeholder on the printer.

`turn-v4/` matches the machine as of 2026-12-09, ported to this build.
Three things differ from the config the machine booted that day, all
deliberate:

- **`kinematics: cartesianxy3z` plus `[bed_joint_carriages]`**, where
  the machine ran `cartesianxy3z2h` with `[stepper_u]`/`[stepper_v]` as
  real homed axes. The hardware is the same; on this build the carriage
  positions are *derived* from the commanded bed pose instead of being
  commanded and homed. See `uv.cfg`.
- **`[tool_changer]` plus a `[tool ...]` section per tool**, where the
  machine had hand-written `T0`/`T1` macros. The offsets are the same
  measured numbers, held absolute and applied as a difference.
- **`_CLIENT_LINEAR_MOVE` also passes `R`**, where the machine's copy
  passed only A and B. `params.R` is never defined on a machine with no
  rotary axis, so the extra clause is inert here; it keeps the macro
  identical across machines instead of forking it per flavour.

`[bed_joint_calibrate]`, `[home_check]` and `[print_journal]` are
commented out. The original reason - those modules living on another
branch - no longer holds: they are on this branch. They stay commented
because nothing here has *booted* this config. Every option each section
sets is read by the module that owns it (checked by reading the
`config.get*` calls, including the `%s_pivot_z_measured` loop), so the
sections should parse, but Klipper refuses to start on an option no
module reads and the only way to know is to try it on the machine.

Uncomment them on the Pi, one section at a time, and watch klippy come
up. Two things to know before that test:

- **The Pi runs the v3 fork, not this port.** Its config says
  `kinematics: cartesianxy3z2h`, which this build does not have. Booting
  `turn-v4/printer.cfg` therefore means switching firmware, not editing
  a config, and it brings the whole derived-carriage change with it. The
  joint geometry itself needs no hand work: `uv.cfg`'s
  `a_joint_home_x` / `b_joint_home_x` were carried over from the
  machine's own logged `[cartesianxy3z2h]` section, and that file says to
  check them against the Pi's `uv.cfg` first.
- **A fit from `[bed_joint_sim_probe]` will not be written** without
  `FORCE=1`: its geometry and endstops are invented, so staging it as
  the calibration the slicer solves against would be a real print
  solved against a guess. A run against the actual bed is unaffected. The settings are kept verbatim because they were measured on this
machine, and a fresh `[bed_joint_calibrate]` default would quietly
replace a measured pivot depth with a guess.

## Turn Rot

`turn-rot/` matches the machine as of 2026-12-15. Six kinematic axes -
X Y Z A B R - on `cartesianxy3zr`, with hand-written `T0`/`T1` macros
over a live `[dual_carriage]`, and rotary homing done by an operator
rather than by an endstop.

**It has never been booted on this build either**, and most of its
numbers are still printer-2's. Its own header carries the machine's TODO
list; the four that matter most are `rotation_distance` on every axis,
the bed drivers' `run_current` (TMC2209s top out near 1.2 A where
printer-2 uses 3 A on TMC5160), the rotary `gear_ratio`, and the 47 mm.

### The 47 mm

The three bed endstops read 354.6 / 307.7 / 307.2, and the spans below
them differ by the same amount. On turn-v4 the three agree within a
millimetre, which is what a common datum looks like. Until someone
measures the three endstop heights directly, no absolute bed move is
safe: sending Z, A and B to one height flattens whatever difference they
hold, and the difference between the bed motors **is** the bed's tilt.
`TURNROT_HOME_3`'s `G1 Z250 A250 B250` did exactly that and is gone;
`BED_GOTO` still does it, deliberately, and now says so.

### The Pi's klippy is older than `bed_axes`

The shared macros ask the toolhead which axes carry the bed. A klippy
built before that status key existed answers nothing, and the macros
then refuse every bed move rather than risk tilting the plate - correct,
but it leaves the machine with no working `PAUSE`, which is what the
first run on the machine hit. `variable_bed_axes: 'zab'` in this
config's `_TURN_CLIENT` block is the bridge: the machine declaring its
own three bed motors. The status key wins over it wherever it exists, so
the line does nothing on an updated build and can be left alone.

Verified by stage 12 of `sim/verify-axes.sh`, which runs the whole
pause/resume/jog sequence against a copy of klippy with the key removed:
with nothing declared every bed move refuses and names both ways out,
with a letter that is not an axis it refuses before moving, and with
`zab` declared all eleven positions match the real build's.

### bed_away is the one value to check first

`config/turn-client-macros.cfg` needs to know which way the bed
coordinate runs, and this config and the machine disagree about it. The
`[stepper_z]` comment says "Homes to MAX (upward)", which would mean a
larger coordinate is *closer* to the nozzle. Everything else assumes the
opposite: `T0` and `T1` back the bed off with `+2`,
`CALIBRATE_Z_OFFSET` approaches at 10 and retreats to 50, and the fork's
own code (`home_check`'s `park_bed`, `tool_changer`'s bed lift) takes
increasing to mean further away. `variable_bed_away: 1` follows the
majority, but it is a guess until one move settles it:

```
G28
_TURN_BED_CLEARANCE DISTANCE=5
```

If the bed moves *towards* the nozzle, set `variable_bed_away: -1` and
fix the `[stepper_z]` comment. Get this wrong and every pause, every
cancel and every tool change drives the bed into the part.

### What is still missing

- **No park point.** `variable_park_x` and `variable_park_y` are `None`,
  so a pause backs the bed off and leaves the toolhead where it is.
  Fill them in once this frame's safe corner is measured; an invented
  one sweeps the nozzle across the part, which is worse than not parking.
- **T1's extruder is new and has never turned.** The machine grew a
  real `[extruder1]` on 2026-12-15 (SKR mini Y driver slot, heater and
  thermistor on the Octopus), which retired `[manual_stepper e1]` - it
  had to, because T0's motor moved onto its pins. `T1` therefore runs
  for the first time, and so does its `SET_RETRACTION`. Check the E
  direction and `rotation_distance` on both extruders before printing;
  `7.44` on `[extruder1]` is only what the manual stepper carried.
- **The second thermistor types are guesses.** `[extruder1]` and the new
  `[heater_bed]` carry `EPCOS 100K B57560G104F` and
  `ATC Semitec 104GT-2`; the machine file marks both "check sensor
  type". A wrong curve reads a plausible-but-false temperature.
- **The safety checks are on now, with printer-2's geometry.**
  `[CartesianXY3ZSafety] disable_safety_checks: False` as of 2026-12-15.
  The section sets nothing else, so every bound comes from the module's
  defaults - and merely having the section present raises
  `extruder_width_tip_to_y` from 6.5 to 33.5 mm, the two default blocks
  disagreeing with each other. `max_ab_discrepancy` runs at its 300 mm
  default, and the module never looks at carriages, so it cannot see the
  one `T0` parks. Expect either false rejections or false confidence
  until this frame is measured.
- **`Z_TILT_ADJUST` is commented out** in `TURNROT_HOME_3` and depends on
  `probe.cfg`, which is not in this repo. `[z_tilt]` itself is
  configured and its `z_positions` are frame geometry, so they transfer.
- **`CALIBRATE_Z_OFFSET` now requires `EXPECTED=`** - the bed coordinate
  the probe should trigger at. It cannot be derived from this file, and
  the old version applied the raw reading instead, which moved the bed by
  about 10 mm. It approaches with `_TURN_BED_TO HEIGHT={EXPECTED + GAP}`
  (`GAP` defaults to 5), so the bed reaches the probe with its tilt
  intact rather than being flattened on the way, as the old
  `G0 Z10 A10 B10` did.
