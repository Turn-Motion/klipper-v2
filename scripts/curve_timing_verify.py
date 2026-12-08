# Verify scripts/curve_timing.py against the real Klipper planner
#
# Usage, two stages:
#
#   1. emit the test G-code
#        python scripts/curve_timing_verify.py emit /tmp/curves.gcode
#
#   2. run it through batch klippy with [move_capture], then diff
#        python scripts/curve_timing_verify.py check /tmp/moves.jsonl
#
# Both stages build the same chains from build_chains(), so the geometry fed
# to curve_timing is exactly the geometry Klipper sees - no G-code parser in
# the loop to disagree about.
#
# Homing is skipped: SET_KINEMATIC_POSITION declares the axes homed, so the
# capture contains only the moves under test.
#
# Batch klippy reads its input in 4096-byte chunks.  If the lookahead runs
# dry at a chunk boundary it flushes to a full stop there, which shows up
# as one or two moves out of tolerance with a 0 mm/s junction.  That is
# the test harness, not the planner: shift the file (e.g. prepend a
# 100-byte comment) and the stop moves or vanishes.
import json, math, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curve_timing as ct

START = (100., 100., 50., 50., 50.)
EPS_T = 5e-6          # the capture rounds times to 6 decimals
EPS_V = 5e-4          # and velocities to 4


def _poly(points, speed, extrude_per_mm=0., origin=START):
    """Build a chain of segments from a list of (x, y) or (x, y, z, a, b).

    Positions are rounded to the precision emit() writes them at, and E is
    accumulated from rounded deltas exactly as the G-code layer does, so the
    planner under test and Klipper see identical numbers.  Without this the
    corner angles differ in the last few digits and the junction velocities
    drift apart by ~1e-3 mm/s.
    """
    segs = []
    e = 0.
    prev = tuple(round(v, 4) for v in
                 (tuple(points[0]) + origin[len(points[0]):]))
    prev_pos = prev + (e,)
    for p in points[1:]:
        cur = tuple(round(v, 4) for v in (tuple(p) + origin[len(p):]))
        d = math.sqrt(sum((cur[i] - prev[i])**2 for i in range(2)))
        e += round(d * extrude_per_mm, 5)
        cur_pos = cur + (e,)
        segs.append((prev_pos, cur_pos, speed))
        prev, prev_pos = cur, cur_pos
    return segs


def _arc(cx, cy, r, a0, a1, n, z=None):
    pts = []
    for i in range(n + 1):
        t = a0 + (a1 - a0) * i / float(n)
        p = (cx + r * math.cos(t), cy + r * math.sin(t))
        pts.append(p if z is None else p + z)
    return pts


def build_chains():
    """[(name, [(start_pos, end_pos, speed), ...]), ...]

    Each chain starts and ends at rest - M400 between them in the G-code.
    """
    chains = []

    # A long straight travel: reaches cruise, so accel + cruise + decel.
    chains.append(("straight_long",
                   _poly([(100., 100.), (400., 100.)], 70.)))

    # Short enough that it never reaches the requested speed.
    chains.append(("straight_short",
                   _poly([(100., 100.), (101.5, 100.)], 70.)))

    # The real case: a fine circle in many short segments, printing.
    chains.append(("circle_fine_extruding",
                   _poly(_arc(200., 150., 25., 0., 2 * math.pi, 180),
                         20., extrude_per_mm=0.033)))

    # Same circle, coarse, so each segment is long enough to matter.
    chains.append(("circle_coarse",
                   _poly(_arc(200., 150., 25., 0., 2 * math.pi, 24), 60.)))

    # Right-angle staircase: every corner is exactly 90 degrees, so the
    # junction limit should pin them to square_corner_velocity.
    zig = [(100., 100.)]
    for i in range(5):
        zig.append((zig[-1][0] + 10., zig[-1][1]))
        zig.append((zig[-1][0], zig[-1][1] + 10.))
    chains.append(("staircase_90deg", _poly(zig, 80.)))

    # A gentle curve at high feedrate - long segments, shallow angles.
    chains.append(("arc_sweeping",
                   _poly(_arc(250., 150., 120., math.pi, 1.5 * math.pi, 40),
                         90.)))

    # Retraction: extrude-only and negative, so the extruder limits it.
    p = START + (0.,)
    chains.append(("retract", [(p, START + (-0.8,), 40.)]))

    # Bed pose change: the Z/A/B group limiter sets the pace.
    chains.append(("bed_lift", _poly([(100., 100., 50., 50., 50.),
                                      (100., 100., 55., 55., 55.)], 50.)))

    # Mixed XY and bed move - the slowest group wins.
    chains.append(("xy_plus_bed", _poly([(100., 100., 50., 50., 50.),
                                         (160., 140., 52., 52., 52.)], 60.)))

    return chains


def emit(path):
    chains = build_chains()
    with open(path, 'w') as f:
        f.write("; curve_timing verification\n")
        f.write("G90\nM83\n")
        f.write("SET_KINEMATIC_POSITION X=%.4f Y=%.4f Z=%.4f A=%.4f B=%.4f\n"
                % START)
        for name, segs in chains:
            f.write("; ---- chain: %s ----\n" % name)
            first = segs[0][0]
            # Jump to the chain start without creating a move Klipper plans
            # alongside the chain itself.
            f.write("SET_KINEMATIC_POSITION"
                    " X=%.4f Y=%.4f Z=%.4f A=%.4f B=%.4f\n" % first[:5])
            prev_e = first[5]
            for start_pos, end_pos, speed in segs:
                words = []
                for axis, i in (('X', 0), ('Y', 1), ('Z', 2),
                                ('A', 3), ('B', 4)):
                    if abs(end_pos[i] - start_pos[i]) > 1e-12:
                        words.append("%s%.4f" % (axis, end_pos[i]))
                de = end_pos[5] - prev_e
                if abs(de) > 1e-12:
                    words.append("E%.5f" % de)
                prev_e = end_pos[5]
                f.write("G1 %s F%.1f\n" % (" ".join(words), speed * 60.))
            f.write("M400\n")
    total = sum(len(s) for _, s in chains)
    print("wrote %s: %d chains, %d segments" % (path, len(chains), total))


def check(jsonl_path):
    captured = []
    with open(jsonl_path) as f:
        for line in f:
            line = line.strip()
            if line:
                cap = json.loads(line)
                # plan() drops zero-length moves, which contribute no time;
                # Klipper still queues them, so drop them here too.
                if cap['md'] <= 0.:
                    continue
                captured.append(cap)

    planned = []
    for name, segs in build_chains():
        total, moves = ct.plan(segs)
        for m in moves:
            planned.append((name, m))

    print("captured %d moves, planned %d" % (len(captured), len(planned)))
    if len(captured) != len(planned):
        print("MOVE COUNT MISMATCH - cannot align; check the emitted G-code")
        return 1

    worst = {}
    failures = 0
    for idx, ((name, m), cap) in enumerate(zip(planned, captured)):
        diffs = {
            'at': abs(m.accel_t - cap['at']),
            'ct': abs(m.cruise_t - cap['ct']),
            'dt': abs(m.decel_t - cap['dt']),
            'sv': abs(m.start_v - cap['sv']),
            'cv': abs(m.cruise_v - cap['cv']),
            'ev': abs(m.end_v - cap['ev']),
            'md': abs(m.move_d - cap['md']),
        }
        bad = [k for k, v in diffs.items()
               if v > (EPS_T if k in ('at', 'ct', 'dt') else EPS_V)]
        prev = worst.get(name, (0., None))
        tmax = max(diffs['at'], diffs['ct'], diffs['dt'])
        if tmax > prev[0]:
            worst[name] = (tmax, idx)
        if bad:
            failures += 1
            if failures <= 10:
                print("  move %d (%s): %s" % (
                    idx, name,
                    "  ".join("%s mine=%.6f klipper=%.6f"
                              % (k, getattr(m, {'at': 'accel_t',
                                                'ct': 'cruise_t',
                                                'dt': 'decel_t',
                                                'sv': 'start_v',
                                                'cv': 'cruise_v',
                                                'ev': 'end_v',
                                                'md': 'move_d'}[k]),
                                 cap[k])
                              for k in bad)))

    print("\nper-chain worst time error:")
    for name, segs in build_chains():
        tmax, idx = worst.get(name, (0., -1))
        mine = sum(m.move_t for n, m in planned if n == name)
        klip = sum(c['at'] + c['ct'] + c['dt']
                   for (n, _), c in zip(planned, captured) if n == name)
        print("  %-24s worst move %.2e s   total mine %.6f  klipper %.6f"
              " (%+.3f%%)"
              % (name, tmax, mine, klip,
                 100. * (mine - klip) / klip if klip else 0.))

    tm = sum(m.move_t for _, m in planned)
    tk = sum(c['at'] + c['ct'] + c['dt'] for c in captured)
    print("\ntotal: mine %.6f s   klipper %.6f s   diff %.2e s (%+.4f%%)"
          % (tm, tk, abs(tm - tk), 100. * (tm - tk) / tk if tk else 0.))
    print("moves with any field out of tolerance: %d / %d"
          % (failures, len(planned)))
    return 1 if failures else 0


if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] not in ('emit', 'check'):
        print(__doc__ or "usage: curve_timing_verify.py emit|check <path>")
        sys.exit(2)
    sys.exit(emit(sys.argv[2]) or 0 if sys.argv[1] == 'emit'
             else check(sys.argv[2]))
