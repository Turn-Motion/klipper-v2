#!/usr/bin/env python3
"""Offline bed-joint geometry calibration (refit probe logs, plan poses).

Thin launcher: the code lives in klippy/extras/bed_joint_calibrate/, the
same package the BED_JOINT_CALIBRATE command uses.

    python scripts/bedjoint_calibrate.py demo
    python scripts/bedjoint_calibrate.py fit LOG.json [--machine M.toml] ...
    python scripts/bedjoint_calibrate.py plan [--machine M.toml] ...

Run any command with --help for its options.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'klippy', 'extras'))

from bed_joint_calibrate.cli import main                         # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
