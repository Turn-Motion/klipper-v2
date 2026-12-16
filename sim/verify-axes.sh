#!/bin/bash
# Verification gate for the multi-flavour kinematics.
#
# One build, three machines.  This script proves that the same host code
# runs every flavour, that the unit tests pass against the compiled C
# solvers, and that each profile boots and moves in batch mode.
#
#   1. make (host build prerequisites)
#   2. build the Linux-process MCU (with the simulated GPIO backend)
#   3. unit tests:
#        test_axis_motion.py  - axis roster, distance groups, move checking,
#                               the rotary modes, the derived carriages,
#                               the order G28 homes the axes in
#        test_tool_changer.py - tool changes: absolute offsets applied as a
#                               difference, named carriages, the carriage
#                               re-asserted after homing
#        test_bed_transforms.py - the g-code transforms that adjust the bed
#        test_z_tilt.py       - the direction of the bed levelling correction
#        test_z_tilt_command.py - a real Z_TILT_ADJUST end to end against a
#                               simulated plate
#        test/bed_joint/*.py  - BED_JOINT_CALIBRATE end to end, the homing
#                               checks, the print journal and pause/resume
#        test_idex_carriages.py - the real idex clearance arithmetic for
#                               two carriages that share an axis
#        test_safety_checks.py - [CartesianXY3ZSafety]'s move gate, which
#                               both printer.cfg and the sim profiles run
#                               with disable_safety_checks: True
#        test_config_templates.py - every machine config and shared macro
#                               file parses and every template compiles
#        test_uv_derived.py   - the derived carriage equations against the
#                               vendored reference solver, with the compiled
#                               C solver REQUIRED
#   4. klippy in batch mode against each profile, plus two targeted
#      checks: that Z_TILT_ADJUST levels the bed rather than doubling
#      the tilt, and that the rotary axis really travels:
#        cartesianxy3z    baseline, five axes
#        cartesianxy3z    + [bed_joint_carriages]: U and V derived from the
#                         bed pose.  Runs the SAME g-code as the baseline -
#                         adding the carriages must not change the g-code.
#        cartesianxy3zr   the same machine plus the rotary R axis
#      and one more that drives real tool changes against the real
#      [dual_carriage] module, the real rails and the real limits.
#
#   5. the shared client macros (config/turn-client-macros.cfg) on the
#      six-axis machine: that a pause backs the bed off without tilting
#      it, that the clearance clamps to the room the tightest bed axis
#      has, that the jog macro passes A, B and R, and that a resume
#      lands back on the pause position.
#
#   6. the same macros against a COPY of klippy with the bed_axes status
#      key removed - the live machine's case, a Pi running a build older
#      than the key.  With nothing declared the bed moves must refuse and
#      say how to fix it; with _TURN_CLIENT's variable_bed_axes set they
#      must reproduce the real build's eleven positions exactly.
#
# Run with:
#   docker compose -f docker-compose.sim.yml run --rm \
#       --entrypoint /klipper/sim/verify-axes.sh klipper-sim
#
# Exits non-zero if any stage fails.
set -u
cd /klipper

RED=""; GRN=""; RST=""
if [ -t 1 ]; then RED=$'\033[31m'; GRN=$'\033[32m'; RST=$'\033[0m'; fi
fail() { echo "${RED}FAIL${RST}: $*"; exit 1; }

find /klipper/scripts -name "*.sh" -exec sed -i 's/\r//' {} + 2>/dev/null || true
sed -i 's/\r//' /klipper/Makefile 2>/dev/null || true

echo "============================================================"
echo " [1/12] clean build tree"
echo "============================================================"
# c_helper.so is NOT built by make - klippy compiles it lazily on first
# start.  Removing it forces a fresh compile below, which is what actually
# validates the C.  distclean drops any stale MCU config so that the Linux
# host MCU is the only target built here (no avr toolchain needed).
rm -f /klipper/klippy/chelper/c_helper.so
make distclean >/dev/null 2>&1
echo "--> clean OK"

echo
echo "============================================================"
echo " [2/12] building Linux host MCU (out/klipper.elf + .dict)"
echo "============================================================"
cp /klipper/sim/linux-mcu.config /klipper/.config
make olddefconfig CROSS_PREFIX= CC=gcc >/dev/null 2>&1
GPIO_ORIG=/tmp/gpio.c.orig
cp /klipper/src/linux/gpio.c "$GPIO_ORIG"
cp /klipper/src/linux/gpio_sim.c /klipper/src/linux/gpio.c
make CROSS_PREFIX= CC=gcc -j"$(nproc)" out/klipper.elf 2>&1 | tail -25
MCU_RC=${PIPESTATUS[0]}
cp "$GPIO_ORIG" /klipper/src/linux/gpio.c
[ "$MCU_RC" -eq 0 ] || fail "MCU build (rc=$MCU_RC)"
[ -f /klipper/out/klipper.dict ] || fail "out/klipper.dict not produced"
echo "--> Linux MCU OK"

echo
echo "============================================================"
echo " [3/12] unit tests"
echo "============================================================"
echo "--- test_axis_motion.py (roster, distance groups, move checking) ---"
python /klipper/test/test_axis_motion.py || fail "test_axis_motion.py"
echo
echo "--- test_tool_changer.py (tool changes end to end) ---"
python /klipper/test/test_tool_changer.py || fail "test_tool_changer.py"
echo
echo "--- test_bed_transforms.py (bed_tilt, z_thermal_adjust, bed_mesh) ---"
python /klipper/test/test_bed_transforms.py || fail "test_bed_transforms.py"
echo
echo "--- test_z_tilt.py (the direction of the levelling correction) ---"
python /klipper/test/test_z_tilt.py || fail "test_z_tilt.py"
echo
echo "--- test_z_tilt_command.py (a real Z_TILT_ADJUST end to end) ---"
python /klipper/test/test_z_tilt_command.py || fail "test_z_tilt_command.py"
echo
# The batch stages below cannot cover this: they run with
# disable_safety_checks: True, as the machine does.
echo "--- test_idex_carriages.py (carriage clearance on a shared axis) ---"
python /klipper/test/test_idex_carriages.py || fail "test_idex_carriages.py"
echo
echo "--- test_safety_checks.py (the bed safety module's move gate) ---"
python /klipper/test/test_safety_checks.py || fail "test_safety_checks.py"
echo
# The machine configs under printers/ are never booted anywhere - they
# name real MCU pins and include files that live on the printer.  This
# parses them the way Klipper does and compiles every macro in them,
# which is the only automatic check they get.
echo "--- test_config_templates.py (every machine config parses) ---"
python /klipper/test/test_config_templates.py || fail "test_config_templates.py"
echo

# BED_JOINT_CALIBRATE and the print-side modules: eleven suites, each
# runnable on its own.  Looped rather than listed so a new one is picked
# up without editing this script.
echo "--- test/bed_joint/ (calibration, homing checks, print journal) ---"
for t in /klipper/test/bed_joint/test_*.py; do
    echo "  $(basename "$t")"
    python "$t" > /tmp/bedjoint.log 2>&1 || {
        cat /tmp/bedjoint.log
        fail "$(basename "$t")"
    }
done
echo
# REQUIRE_C_SOLVER makes an unavailable compiled solver a hard failure, so
# this stage cannot silently degrade to the Python transcription.
echo "--- test_uv_derived.py (vs the vendored reference solver) ---"
REQUIRE_C_SOLVER=1 python /klipper/test/test_uv_derived.py \
    || fail "test_uv_derived.py"

run_profile () {
    local label="$1" cfg="$2" gcode="$3" step="$4"
    echo
    echo "============================================================"
    echo " [$step/12] klippy batch: $label"
    echo "        config: $cfg"
    echo "        gcode : $gcode"
    echo "============================================================"
    local log="/tmp/klippy_${label}.log"
    rm -f "$log" "/tmp/ser_${label}.out"
    # [gcode_arcs] is not enabled on the production printer, so add it in a
    # temp config that includes the real one rather than diverging the
    # committed sim configs.  The include is an absolute path, so includes
    # *inside* the profile still resolve next to the profile itself.
    local tmpcfg="/tmp/cfg_${label}.cfg"
    printf '[include %s]\n\n[gcode_arcs]\nresolution: 1.0\n' "$cfg" \
        > "$tmpcfg"
    python klippy/klippy.py "$tmpcfg" \
        -i "$gcode" \
        -o "/tmp/ser_${label}.out" \
        -d /klipper/out/klipper.dict \
        -l "$log"
    local rc=$?
    echo "--- klippy exit code: $rc ---"

    # klippy.log embeds the whole config file between these markers.  Strip
    # it before scanning for errors, otherwise Jinja macro text in the
    # config trips the error patterns.
    local scan="/tmp/scan_${label}.log"
    sed '/^===== Config file =====/,/^=======================$/d' \
        "$log" > "$scan"

    if grep -qE "Traceback \(most recent call last\)" "$scan"; then
        grep -A 25 "Traceback (most recent call last)" "$scan" | head -40
        fail "$label: python traceback"
    fi
    if grep -qiE "Internal error|MCU .* shutdown|Lost communication" "$scan";
    then
        grep -iE "Internal error|shutdown|Lost communication" "$scan" | head -20
        fail "$label: klippy shutdown"
    fi
    if grep -qiE "Unable to load module|is not a valid config|Option .* is not valid|Unknown command|Must home first|NameError|AttributeError" "$scan"; then
        grep -inE "Unable to load module|is not a valid config|Option .* is not valid|Unknown command|Must home first|NameError|AttributeError" "$scan" | head -20
        fail "$label: config or command error"
    fi
    [ "$rc" -eq 0 ] || fail "$label: klippy exited $rc"

    echo "--- chelper compile ---"
    grep -E "Building C code module|Unable to build" "$log" | head -3
    echo "--- kinematics ---"
    grep -E "cartesianxy3z[r]?: axes=|bed_joint_carriages: " "$log" | head -3
    echo "--- homing ---"
    grep -iE "Coordinated bed homing|Homing [A-Z] axis" "$log" | head -8
    echo "--- final position ---"
    grep -E "^(mcu:|stepper:|kinematic:|toolhead:|gcode:)" "$log" | tail -6
    echo "${GRN}PASS${RST}: $label"
}

run_profile "baseline" /klipper/sim/printer.sim.cfg \
            /klipper/gcode/bed_pose_smoke.gcode 4
run_profile "uvderived" /klipper/sim/printer.sim.uvderived.cfg \
            /klipper/gcode/bed_pose_smoke.gcode 5
run_profile "rotary" /klipper/sim/printer.sim.rotary.cfg \
            /klipper/gcode/rotary_smoke.gcode 6

# Levelling without a probe.  The g-code states the trigger heights, so
# it states the bed; the only question left is what the code does about
# it.  Pass 1 describes a bed 0.8mm out of level at B and pass 2
# describes the bed the correct correction produces, so a wrong sign
# cannot pass both.
run_profile "ztilt" /klipper/sim/printer.sim.ztilt.cfg \
            /klipper/gcode/ztilt_sign_check.gcode 7

# rotary_smoke.gcode returns R to zero, so its final position cannot
# show whether R moved at all.  This one finishes at a non-zero angle.
run_profile "rotrav" /klipper/sim/printer.sim.rotary.cfg \
            /klipper/gcode/rotary_travel_check.gcode 8

# Real tool changes: the offsets, the carriage swap and the re-assert
# after a mid-file G28, judged against the real rails rather than fakes.
run_profile "toolchange" /klipper/sim/printer.sim.cfg \
            /klipper/gcode/tool_change_check.gcode 9

run_profile "gantry" /klipper/sim/printer.sim.gantry.cfg \
            /klipper/gcode/gantry_tool_check.gcode 10

# The shared client macros.  A pause on a three-screw bed is the case the
# stock Mainsail macros get wrong: they lift Z alone, and the difference
# between the bed motors IS the bed's tilt.
run_profile "clientmacros" /klipper/sim/printer.sim.turnrot.cfg \
            /klipper/gcode/turnrot_pause_check.gcode 11

echo
echo "--- derived carriage positions (uvderived only) ---"
grep -E "^stepper: " /tmp/klippy_uvderived.log | tail -1 | tr ' ' '\n' \
    | grep -E "stepper_[uv]:" || echo "(no stepper_u/stepper_v in the report)"
echo
echo "--- bed levelling correction (ztilt only) ---"
grep -E "^z_tilt: " /tmp/klippy_ztilt.log \
    || fail "ztilt: no z_tilt report - the correction never ran"
# ztilt_sign_check.gcode states a bed 0.8mm out of level at B, so the
# correct correction is known in advance: Z and A move down by about
# 0.267 and B moves UP by about 0.533.  Inverting the sign flips all
# three, which is what this catches.  The second pass is asserted only
# to be stable; it cannot prove the first pass levelled the bed,
# because a static g-code file states its own trigger heights.
python - <<'ZTPY' || fail "ztilt: wrong correction"
import re, sys
lines = [l for l in open('/tmp/klippy_ztilt.log')
         if l.startswith('z_tilt: ')]
if len(lines) != 2:
    sys.exit("expected two levelling passes, got %d" % (len(lines),))
def offsets(line):
    tail = line.split("gcode offsets", 1)[1]
    return [float(v) for v in re.findall(r"=(-?[0-9.]+)", tail)]
first, second = offsets(lines[0]), offsets(lines[1])
print("pass 1 offsets Z/A/B: %s" % (first,))
print("pass 2 offsets Z/A/B: %s" % (second,))
want = [-0.266667, -0.266667, 0.533333]
TOL = 0.005   # stepper quantisation on a 5mm screw at 16 microsteps
for name, got, exp in zip("ZAB", first, want):
    if abs(got - exp) > TOL:
        sys.exit("%s offset %+.6f, expected %+.6f (tol %.3f)"
                 % (name, got, exp, TOL))
if max([abs(a - b) for a, b in zip(first, second)]) > 1e-9:
    sys.exit("the second pass moved the correction: %s -> %s"
             % (first, second))
print("correction matches the stated bed, and the second pass is stable")
ZTPY

echo "--- rotary axis position (rotary only) ---"
grep -E "^kinematic: " /tmp/klippy_rotary.log | tail -1 \
    || echo "(no kinematic position report)"
echo "--- rotary axis travel (rotrav only) ---"
grep -E "^toolhead: " /tmp/klippy_rotrav.log | tail -1
# rotary_travel_check.gcode finishes at R=45, so any other value means
# the axis did not follow the commanded moves.
if ! grep -E "^toolhead: " /tmp/klippy_rotrav.log | tail -1 \
     | grep -q "R:45.000000"; then
    fail "rotrav: R did not finish at 45 degrees"
fi
echo "R finished at the commanded 45 degrees"

echo
echo "--- tool changes (toolchange only) ---"
grep -E "^tool_changer: " /tmp/klippy_toolchange.log \
    || fail "toolchange: no tool_changer report - no change ever ran"
# tool_change_check.gcode selects T1, homes, selects T1 again and then
# T0.  The offsets are the machine's measured pair, so the numbers are
# known in advance; and the restore line has to be there, because
# without it the file would finish printing from the wrong nozzle.
python - <<'TCPY' || fail "toolchange: wrong tool changes"
import sys
lines = [l.split('tool_changer: ', 1)[1].strip()
         for l in open('/tmp/klippy_toolchange.log')
         if l.startswith('tool_changer: ')]
for l in lines:
    print("  " + l)
changes = [l for l in lines if ' active ' in l]
if len(changes) != 3:
    sys.exit("expected three changes (T1, T1 again, T0), got %d"
             % (len(changes),))
want = [
    "T1 active carriage=dual_carriage extruder=extruder1"
    " offset=0.0000,-6.0000,0.4000,0.4000,0.4000",
    "T1 active carriage=dual_carriage extruder=extruder1"
    " offset=0.0000,-6.0000,0.4000,0.4000,0.4000",
    "T0 active carriage=x extruder=extruder"
    " offset=0.0000,0.0000,0.0000,0.0000,0.0000",
]
for got, exp in zip(changes, want):
    if got != exp:
        sys.exit("change line:\n  got %s\n  want %s" % (got, exp))
restored = [l for l in lines if l.startswith('restored ')]
if len(restored) != 1:
    sys.exit("expected exactly one carriage restore after the mid-file"
             " G28, got %d: %s" % (len(restored), restored))
if 'T1' not in restored[0] or 'dual_carriage' not in restored[0]:
    sys.exit("the wrong carriage was restored: %s" % (restored[0],))
print("three changes with the measured offsets, and T1 survived the G28")
TCPY

echo
echo "--- three tools on two gantries (gantry only) ---"
grep -E "^tool_changer: " /tmp/klippy_gantry.log \
    || fail "gantry: no tool_changer report - no change ever ran"
# gantry_tool_check.gcode runs T0, T1, T2, a mid-file G28 and then T0.
# T2 is the case this profile exists for: a tool whose carriages are on
# two different axes, which has to be selected on both and put back on
# both after the G28.
python - <<'GPY' || fail "gantry: wrong tool changes"
import sys
lines = [l.split('tool_changer: ', 1)[1].strip()
         for l in open('/tmp/klippy_gantry.log')
         if l.startswith('tool_changer: ')]
for l in lines:
    print("  " + l)
changes = [l for l in lines if ' active ' in l]
want = [
    "T0 active carriage=x, y extruder=extruder"
    " offset=0.0000,0.0000,0.0000,0.0000,0.0000",
    "T1 active carriage=dual_carriage, y extruder=extruder1"
    " offset=0.0000,-6.0000,0.4000,0.4000,0.4000",
    "T2 active carriage=x2, y2 extruder=extruder2"
    " offset=0.3000,-12.0000,0.9000,0.9000,0.9000",
    "T0 active carriage=x, y extruder=extruder"
    " offset=0.0000,0.0000,0.0000,0.0000,0.0000",
]
if changes != want:
    sys.exit("change lines:\n  got  %s\n  want %s"
             % ("\n       ".join(changes), "\n       ".join(want)))
restored = [l for l in lines if l.startswith('restored ')]
if len(restored) != 1:
    sys.exit("expected exactly one restore after the mid-file G28, got"
             " %d: %s" % (len(restored), restored))
if 'x2, y2' not in restored[0]:
    sys.exit("T2 has carriages on two axes, so both have to come back,"
             " but the restore says: %s" % (restored[0],))
print("T2 was selected and restored on BOTH of its axes")
GPY

echo
echo "--- pause, resume and jog through the shared client macros ---"
# turnrot_pause_check.gcode takes ten GET_POSITION readings at points its
# own header numbers.  Everything asserted below is arithmetic that was
# known before the run: the bed starts 0.2 and 1.0 mm out of level and
# has to still be 0.2 and 1.0 mm out of level after every bed move, the
# clearance is 5 mm where there is room and exactly 2.0 mm where Z has
# only 2.0 mm left, and a resume has to land back on the position the
# pause was taken at.
python - <<'CMPY' || fail "clientmacros: the client macros moved the wrong things"
import re, sys

LOG = '/tmp/klippy_clientmacros.log'
TOL = 1e-4
rows = []
for line in open(LOG):
    if not line.startswith('toolhead: '):
        continue
    rows.append(dict((m.group(1), float(m.group(2))) for m in
                     re.finditer(r'([A-Z]):(-?[0-9.]+)', line)))
if len(rows) != 11:
    sys.exit("expected eleven GET_POSITION readings, got %d" % (len(rows),))
BED = ('Z', 'A', 'B')
for i, r in enumerate(rows, 1):
    print("  %2d  %s" % (i, " ".join("%s=%.4f" % (a, r[a])
                                     for a in "XYZABRE")))

def close(got, want, what):
    if abs(got - want) > TOL:
        sys.exit("%s: %.6f, expected %.6f" % (what, got, want))

def bed_delta(a, b, what, want):
    # Every bed axis has to move by the SAME amount, or the move tilted
    # the bed instead of raising it.
    deltas = [rows[b][ax] - rows[a][ax] for ax in BED]
    if max(deltas) - min(deltas) > TOL:
        sys.exit("%s tilted the bed: Z/A/B moved %s" % (what, deltas))
    close(deltas[0], want, "%s bed move" % (what,))
    return deltas[0]

# 2 -> 3  the pause.  5 mm of room everywhere, so 5 mm it is.
bed_delta(1, 2, "pause", 5.0)
close(rows[2]['X'], 40.0, "pause park X")
close(rows[2]['Y'], -90.0, "pause park Y")

# 3 -> 4  the resume returns to the position the pause was taken at.
for ax in "XYZABR":
    close(rows[3][ax], rows[1][ax], "resume %s" % (ax,))

# 5  the jog passes R, which the stock macro drops, and leaves the bed be.
close(rows[4]['X'], 120.0, "jog X")
close(rows[4]['Y'], 20.0, "jog Y")
close(rows[4]['R'], 30.0, "jog R")
for ax in BED:
    close(rows[4][ax], rows[3][ax], "jog left %s alone" % (ax,))

# 6  ...and A and B, relative.
bed_delta(4, 5, "relative bed jog", -3.0)

# 7 -> 8  Z has 2.0 mm left and the others have well over 100, so the
# 50 mm that was asked for comes out as 2.0 mm on ALL THREE.  A macro
# that clamped per axis instead would move Z by 2 and the others by 50.
bed_delta(6, 7, "clamped clearance", 2.0)
close(rows[7]['Z'], 438.8, "clamped clearance stops at Z's maximum")

# 10  a cancel that was not preceded by a pause still backs the bed off
# and parks.
bed_delta(8, 9, "cancel", 5.0)
close(rows[9]['X'], 40.0, "cancel park X")
close(rows[9]['Y'], -90.0, "cancel park Y")

# The filament hooks.  These are the EXTRUDER's own positions, so G92
# does not show up in them - the g-code set the E origin to 500 and left
# the extruder at 0.  The configured retract is 1 mm, so a pause has to
# leave the extruder at -1 and a resume has to bring it back to 0.  A
# retract written without M83 would be an ABSOLUTE move to E=-1, which
# against an origin of 500 winds 499 mm of filament IN; that is the
# failure these four numbers are here to catch.
close(rows[1]['E'], 0.0, "E before the pause")
close(rows[2]['E'], -1.0, "the pause retract")
close(rows[3]['E'], 0.0, "the resume unretract")
close(rows[9]['E'], -1.0, "the cancel retract")

# 11  _TURN_BED_TO is the tilt-preserving counterpart of "G1 Z<h> A<h>
# B<h>".  The bed went to 305 / 305.4 / 306.2 and was then asked for 200,
# so the first bed axis lands on 200 and the other two keep their 0.4 and
# 1.2 - where a plain absolute move would have made all three 200.
close(rows[10]['Z'], 200.0, "_TURN_BED_TO put the first bed axis on 200")
close(rows[10]['A'] - rows[10]['Z'], 0.4, "_TURN_BED_TO kept A's offset")
close(rows[10]['B'] - rows[10]['Z'], 1.2, "_TURN_BED_TO kept B's offset")

print("pause/resume/cancel keep the bed's tilt, the clearance clamps to"
      " 2.0 mm, the jog reaches A/B/R, the retract is relative, and"
      " _TURN_BED_TO moves to a height without levelling")
CMPY

# ---------------------------------------------------------------------------
# [12/12]  The same macros on a klippy that does not publish bed_axes.
#
# This is the live-machine case: the Pi runs a build older than the
# bed_axes status key, so the roster cannot answer and the macros fall
# back to _TURN_CLIENT's variable_bed_axes.  Three things have to hold.
#
#   * with NEITHER source, every bed move refuses and says so.  Silence
#     here is the dangerous outcome: the caller's next line is a park,
#     and a park that runs after a bed move that quietly did nothing
#     sweeps the nozzle across the part at printing height.
#   * a letter that is not an axis refuses too, before anything moves.
#   * with the letters declared, the machine behaves EXACTLY as it does
#     on a build that publishes them - all eleven readings identical.
#
# The old build is a COPY of klippy with the one line removed, so the
# repo is never modified; the copy carries klippy/chelper, so the
# compiled solvers come along with it.
echo
echo "============================================================"
echo " [12/12] the client macros on a klippy without bed_axes"
echo "============================================================"
rm -rf /tmp/oldklippy
cp -r /klipper/klippy /tmp/oldklippy
python - <<'PATCHPY' || fail "oldbuild: could not remove the bed_axes status key"
import io, sys
p = '/tmp/oldklippy/kinematics/axis_kinematics.py'
t = io.open(p).read()
old = "            'bed_axes': bed,\n"
if t.count(old) != 1:
    sys.exit("expected exactly one bed_axes status line, found %d - if the"
             " key moved, move this stage with it" % (t.count(old),))
io.open(p, 'w').write(t.replace(old, ''))
print("  old build prepared: the status key is gone")
PATCHPY

run_oldbuild () {   # label  extra-config
    local label="$1" extra="$2"
    local cfg="/tmp/old_${label}.cfg" log="/tmp/old_${label}.log"
    { printf '[include /klipper/sim/printer.sim.turnrot.cfg]\n\n'
      printf '[gcode_arcs]\nresolution: 1.0\n\n'
      printf '%s' "$extra"; } > "$cfg"
    rm -f "$log"
    python /tmp/oldklippy/klippy.py "$cfg" \
        -i /klipper/gcode/turnrot_pause_check.gcode \
        -o "/tmp/old_ser_${label}.out" \
        -d /klipper/out/klipper.dict -l "$log" >/dev/null 2>&1
    echo "$?" > "/tmp/old_${label}.rc"
}

# (a) nothing declared: the bed must refuse, loudly.
run_oldbuild nodeclare ""
if [ "$(cat /tmp/old_nodeclare.rc)" = "0" ]; then
    fail "oldbuild: a build without bed_axes ran the whole file - the bed moves have to refuse"
fi
if ! grep -q "variable_bed_axes is empty" /tmp/old_nodeclare.log; then
    grep -iE "error|exception" /tmp/old_nodeclare.log | head -5
    fail "oldbuild: it refused, but not with the message that says how to fix it"
fi
echo "  no bed_axes and nothing declared -> refused, and named both ways out"

# (b) a letter this machine does not have.
run_oldbuild typo "[gcode_macro _TURN_CLIENT]
variable_bed_axes: 'zq'
"
if ! grep -q "is not an axis on this machine" /tmp/old_typo.log; then
    fail "oldbuild: a bed axis letter that does not exist was accepted"
fi
echo "  a letter that is not an axis     -> refused before anything moved"

# (c) declared: identical to the real build, reading for reading.
run_oldbuild declared "[gcode_macro _TURN_CLIENT]
variable_bed_axes: 'zab'
"
if [ "$(cat /tmp/old_declared.rc)" != "0" ]; then
    sed '/^===== Config file =====/,/^=======================$/d' \
        /tmp/old_declared.log | grep -iE "error|exception" | head -5
    fail "oldbuild: the declared letters did not get the file to run"
fi
grep -E "^toolhead: " /tmp/old_declared.log > /tmp/old_declared.pos
grep -E "^toolhead: " /tmp/klippy_clientmacros.log > /tmp/real.pos
if ! diff -q /tmp/real.pos /tmp/old_declared.pos >/dev/null; then
    echo "--- the build that publishes bed_axes ---"; cat -n /tmp/real.pos
    echo "--- the build that does not, with the letters declared ---"
    cat -n /tmp/old_declared.pos
    fail "oldbuild: the declared letters moved the machine differently"
fi
echo "  the letters declared instead    -> all $(wc -l < /tmp/real.pos) readings identical to the real build"


echo
echo "============================================================"
echo " ${GRN}ALL CHECKS PASSED${RST}"
echo "   cartesianxy3z    - baseline, five axes"
echo "   + bed joints     - U and V derived from the bed pose"
echo "   cartesianxy3zr   - the same machine plus the rotary R axis"
echo "   bed levelling    - Z_TILT_ADJUST converges in one pass"
echo "   rotary travel    - R really moves, and ends where commanded"
echo "   tool changes     - offsets applied as a difference, T1 survives G28"
echo "   two gantries     - a tool with its own X and Y, on both axes"
echo "   client macros    - pause/resume/jog keep the bed's tilt, and"
echo "                      reach every axis the machine has"
echo "   old klippy       - without the bed_axes status key: refuses, or"
echo "                      with the letters declared, behaves the same"
echo "============================================================"
