"""Shared simulation and operator test helpers across supervisor and replay tests."""

import contextlib
import sqlite3
from collections import deque
from collections.abc import Callable
from pathlib import Path

import numpy as np

from hivelab.arm.sim import ManualClock, SimArm
from hivelab.constants import CONTROL_PERIOD_S
from hivelab.runlog import RunLog
from hivelab.safety.limits import RobotLimits, load_limits
from hivelab.supervisor import Request


class ScriptedOperator:
    """Deterministic Operator driving scripted requests and recording alerts."""

    def __init__(self, script: list[tuple[Callable[[], bool], Request]] | None = None) -> None:
        self._steps: deque[tuple[Callable[[], bool], object]] = deque(script or [])
        self.alerts: list[str] = []

    def poll(self) -> object | None:
        if self._steps and self._steps[0][0]():
            _, request = self._steps.popleft()
            return request
        return None

    def alert(self, message: str) -> None:
        self.alerts.append(message)


def query_all(db_path: Path, sql: str) -> list[tuple]:
    """Read SQLite rows from a separate connection."""
    with contextlib.closing(sqlite3.connect(db_path)) as con:
        return con.execute(sql).fetchall()


def make_sim_env(
    tmp_path: Path,
    *,
    q_init: np.ndarray | None = None,
    time_constant_s: float = 0.05,
    limits: RobotLimits | None = None,
    on_wait: Callable[[int, float], None] | None = None,
    max_waits: int = 10_000,
) -> tuple[SimArm, ManualClock, RobotLimits, RunLog, Callable[[float], None]]:
    """Build SimArm (half-period offset clock), RunLog (still clock), and wait_until."""
    lim = load_limits() if limits is None else limits
    clock = ManualClock(0.0)
    arm = SimArm(q_rad=q_init, clock=clock, time_constant_s=time_constant_s)
    # Start the drill clock half a frame period off the grid (step 07 re-review, MINOR 3).
    clock.advance(0.5 * CONTROL_PERIOD_S)
    run_log = RunLog(tmp_path, backend="sim", limits=lim, clock=lambda: 0.0)
    wait_count = 0

    def wait_until(target_s: float) -> None:
        nonlocal wait_count
        wait_count += 1
        if wait_count > max_waits:
            raise AssertionError(
                f"scripted drill stalled after {max_waits} waits at t={clock():.3f}s"
            )
        delta = target_s - clock()
        if delta > 0.0:
            clock.advance(delta)
        if on_wait is not None:
            on_wait(wait_count, clock())

    return arm, clock, lim, run_log, wait_until
