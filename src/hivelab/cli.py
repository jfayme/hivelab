"""The ``hivelab`` command: ``mirror`` (sub-plan 09, D7) and ``replay`` (09b, D7).

Inc 12 adds ``move-joints``. Usage errors exit with status 2 through argparse.
``hivelab mirror`` returns 0 when the duration ends or on Ctrl-C, 1 if the meshes are
missing or the arm cannot be read, and 2 for ``--hardware`` until ``MotorBridgeArm``
exists (Inc 10). ``hivelab replay`` returns 0 if the replay reproduces the run, and 1 for
a mismatch or a run it cannot read or replay.
"""

import argparse
import sys
import time
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from hivelab.arm.backend import ArmBackendError
from hivelab.arm.sim import SimArm
from hivelab.mirror import MeshcatArmView, duration_cycles, preview_pose, run_mirror
from hivelab.replay import (
    ReplayError,
    compare_with_log,
    read_run,
    replay_report,
    replay_run,
    run_limits,
)
from hivelab.runlog import RunLogError
from hivelab.safety.limits import load_limits

# The meshes are not in git (data/README.md). They are found from this file, three
# folders below the repository, as runlog.py finds the repository.
_MESH_DIR = Path(__file__).resolve().parents[2] / "data/robot_model/rebot_b601_rs/meshes"


def _sleep_until(time_s: float) -> None:
    """Sleep until ``time.monotonic()`` reaches ``time_s``; never spin (08a build note)."""
    delay_s = time_s - time.monotonic()
    if delay_s > 0:
        time.sleep(delay_s)


def _parser() -> argparse.ArgumentParser:
    """Build the command-line parser."""
    parser = argparse.ArgumentParser(prog="hivelab")
    commands = parser.add_subparsers(dest="command", required=True)
    mirror = commands.add_parser(
        "mirror", help="read-only live view of the arm; never enables or commands it"
    )
    mirror.add_argument(
        "--pose-rad",
        nargs=6,
        type=float,
        metavar="Q",
        help="start the simulated arm at this pose (joints 1-6, rad) and check it (Gate 2)",
    )
    mirror.add_argument("--duration-s", type=float, help="seconds to run (default: until Ctrl-C)")
    mirror.add_argument("--mesh-dir", type=Path, default=_MESH_DIR, help="the meshes folder")
    mirror.add_argument("--hardware", action="store_true", help="the real arm (from Inc 10)")
    # R3: the limits are drawn unless --no-limits; --show-limits states the default.
    limits_group = mirror.add_mutually_exclusive_group()
    limits_group.add_argument("--show-limits", dest="show_limits", action="store_true")
    limits_group.add_argument("--no-limits", dest="show_limits", action="store_false")
    mirror.set_defaults(show_limits=True)

    replay = commands.add_parser(
        "replay", help="rebuild a run's safety decisions from its log and compare (09b)"
    )
    replay.add_argument("run", type=Path, help="the run's folder in data/runs, or its run.sqlite")
    return parser


def _replay(run_path: Path) -> int:
    """Run ``hivelab replay``: 0 if the run is reproduced, 1 for a mismatch or an error (D7)."""
    try:
        run = read_run(run_path)
        result = replay_run(run, run_limits(run))
        mismatches = compare_with_log(run, result)
        report = replay_report(run, result, mismatches)
    except (FileNotFoundError, ReplayError, RunLogError) as error:
        print(f"hivelab replay: {error}", file=sys.stderr)
        return 1
    print(report)
    return 1 if mismatches else 0


def main(argv: Sequence[str] | None = None) -> int:
    """Run the ``hivelab`` command; return its exit status."""
    parser = _parser()
    args = parser.parse_args(argv)
    if args.command == "replay":
        return _replay(args.run)

    # --hardware is refused before anything is loaded, built or opened, and never falls
    # back to the simulated arm (D7, pre-check note 4).
    if args.hardware:
        if args.pose_rad is not None:
            parser.error("--pose-rad previews a pose on the simulated arm, not with --hardware")
        print("hivelab mirror --hardware: MotorBridgeArm arrives in Inc 10; nothing was opened")
        return 2
    # The same rule as run_mirror's, checked here so a bad value is a usage error before
    # the viewer starts.
    if args.duration_s is not None:
        try:
            duration_cycles(args.duration_s)
        except ValueError as error:
            parser.error(f"--duration-s: {error}")

    limits = load_limits()
    # The simulated arm is built before the viewer, which takes about 1.4 s to start, so
    # its first status frames have arrived when the mirror first reads it (pre-check note 3).
    if args.pose_rad is None:
        arm = SimArm()
    else:
        pose_rad = np.array(args.pose_rad)
        try:
            arm = SimArm(q_rad=pose_rad)
            preview = preview_pose(pose_rad, limits)
        except ValueError as error:  # NaN, inf, or beyond the motors' 4π encoding range
            parser.error(f"--pose-rad: {error}")
        print("\n".join(preview))

    try:
        view = MeshcatArmView(args.mesh_dir, limits if args.show_limits else None)
    except FileNotFoundError as error:
        print(f"hivelab mirror: {error}", file=sys.stderr)
        return 1

    print("hivelab mirror: the simulated arm (SimArm), read-only; Ctrl-C ends")
    try:
        summary = run_mirror(
            arm.read_state,
            limits,
            show=view.show,
            report=print,
            clock=time.monotonic,
            wait_until=_sleep_until,
            duration_s=args.duration_s,
        )
    except ArmBackendError as error:
        print(f"hivelab mirror: the arm cannot be read, the view is stopped: {error}")
        return 1
    print(
        f"hivelab mirror ended after {summary.cycles} readings: {summary.overruns} overruns, "
        f"{summary.restarts} consensus restarts, {summary.untrusted_cycles} untrusted "
        f"readings, {summary.not_drawn} not drawn; bad frames per joint "
        f"{summary.bad_frames.tolist()}"
    )
    return 0
