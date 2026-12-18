# Step 09: `hivelab mirror`

- **Master plan:** `../foundation.md` (Inc 9; section 6, "Plausibility of each reading"; Gate 2; Gate 3; the later safety monitor under Inc 9)
- **Progress and approval:** `./progress.md`
- **Estimated session:** build about 70 min (Gemini), tests about 60 min (Claude). The step is about 230 changed lines, about 1.5 sessions. It stays one step because Gate 2 needs all of it. If the build passes about 300 lines, stop after step 3 and split: 9a (judge, loop and command, text only) and 9b (MeshCat view and pose preview).

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh; at your request on 2026-12-18, in place of Gemini) · **Tests:** `Gemini` (Hydrogen at High) · **Pre-check:** `Gemini` (Neon at High) · **sci-review:** `Gemini` (Neon at High), the model that did not build
- **Branch:** `sci-foundation` (the plan's only branch). Not pushed before Inc 9 is done and you have reviewed it (your decision, 2026-12-18).
- **Prerequisite:** Inc 8b `DONE` with its follow-up (`764bd17`, `7be9c5f`; re-check `SAFE TO MERGE`, `5800e70`).
- **Read first:** this file; `./progress.md`; `../foundation.md` section 6 (the plausibility bullet: "`hivelab mirror` shows these flags and never stops on them"), Inc 9, Gate 2 and Gate 3; `src/hivelab/safety/feedback.py` (`start_feedback`, `check_state`, `FeedbackFault`); `src/hivelab/supervisor.py` `_startup_checks` (the consensus window D2 copies); `src/hivelab/commands.py` `_Move.wait_for_cycle` (the overrun rule); `src/hivelab/arm/sim.py`; `src/hivelab/robot/model.py`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/09-mirror.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/09-mirror.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/09-mirror.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 09 of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
A read-only live view of the arm: `hivelab mirror` draws the joint angles in MeshCat and prints the tool position, temperatures, feedback ages and the gate's verdict on each reading, never enabling or commanding. This is the instrument for Gate 2 (you approve pose A on the simulated arm) and Gate 3 (`--hardware`, from Inc 10: signs, zero and URDF against the real arm).

## 2. Known Answers Needed
- **Builds on:** `SimArm` (Inc 7); `start_feedback`, `check_state` and `FeedbackFault` (Inc 5b, 5c, 8b follow-up); `check_target` and `check_path` (Inc 5a, 8b follow-up); `min_jerk_trajectory` (Inc 6); `load_limits` (Inc 4); `fk_tcp` and `URDF_PATH` (Inc 2); `JOINT_NAMES` and `CONTROL_PERIOD_S` (`constants.py`).
- **No new reference values.** Existing rows used: the `feedback,*` rows, the temperature ladder, the joint ranges, the task-space and arm-clearance bounds, the gravity caps and `park_pose`.
- **Probe facts** (Claude, 2026-12-18, Windows laptop, `pinocchio` 3.9.0, `meshcat` 0.3.2; script not kept, rerun on request):
  - With `package_dirs` set to the meshes folder itself, `pin.buildModelsFromUrdf(..., geometry_types=pin.GeometryType.VISUAL)` resolves the URDF's `../meshes/...` paths and returns `(model, visual_model)`, 25 visual geometries. A missing folder raises `ValueError: Mesh ../meshes/shared/base_link.STL could not be found.`
  - The full model (8 joints, both fingers at 0) gives the same `gripper_end` pose as `fk_tcp`: difference 0.0 over 200 seeded poses.
  - `MeshcatVisualizer(model, visual_model, visual_model)` starts in 1.4 s. One `display()` takes 15 ms (median) and up to 36 ms, so it cannot run in every 20 ms cycle.
- **Meshes:** the copy in `refs/code/reBot-DevArm` is at commit `7faab15`, the URDF's commit (`SOURCE.md`).

## 3. Design Decisions and Scope

Files:
- `src/hivelab/mirror.py` (new, about 150 lines with docstrings).
- `src/hivelab/cli.py` (new, about 60 lines).
- `pyproject.toml` (`[project.scripts] hivelab = "hivelab.cli:main"`).
- `data/README.md` (the mesh row).
- The Inc 9 card in `../foundation.md`.
- The meshes are copied locally only. `data/` is not in git.

```python
# mirror.py (SI units; arrays shape (6,), joints 1-6)
@dataclass(frozen=True)
class Verdict:
    trusted: bool  # the gate holds a history and this reading raised no fault
    fault_class: FaultClass | None  # most severe class of this reading's faults, else None
    reasons: tuple[str, ...]  # every warning, fault or consensus reason, one line each


class MirrorJudge:  # D2
    def __init__(self, limits: RobotLimits) -> None: ...
    def judge(self, state: JointState) -> Verdict: ...

    restarts: int  # consensus restarts after a fault
    bad_frames: np.ndarray  # property: (6,) int, bad frames the gate's histories counted


@dataclass(frozen=True)
class MirrorSummary:
    cycles: int
    overruns: int
    restarts: int
    untrusted_cycles: int
    not_drawn: int  # draws skipped because an angle was not finite
    bad_frames: np.ndarray  # (6,) int, read-only


def run_mirror(
    read_state: Callable[[], JointState],
    limits: RobotLimits,
    *,
    show: Callable[[np.ndarray], None],
    report: Callable[[str], None],
    clock: Callable[[], float],
    wait_until: Callable[[float], None],
    duration_s: float | None = None,  # None: until Ctrl-C
) -> MirrorSummary: ...


def preview_pose(q_rad: np.ndarray, limits: RobotLimits) -> tuple[str, ...]: ...  # D6
def full_model_q(model: pin.Model, q_rad: np.ndarray) -> np.ndarray: ...  # (model.nq,), D5


class MeshcatArmView:  # D5
    def __init__(self, mesh_dir: Path) -> None: ...

    url: str

    def show(self, q_rad: np.ndarray) -> None: ...


# cli.py
def main(argv: Sequence[str] | None = None) -> int: ...  # D7
```

Decisions (**for your approval**):
- **D1. Read-only by construction.** `run_mirror` gets only a `read_state` callable, never the backend. `mirror.py` calls nothing that enables, commands or stops an arm; only `main` holds the backend, to build it. A stray call would otherwise enable the arm at Gate 3. Rejected: passing the `ArmBackend` and relying on tests alone.
- **D2. The flags are the gate's own verdict.** Each reading is judged with `check_state`, against a history started by `start_feedback`. The consensus runs over the last `feedback_startup_readings_min` readings, one per cycle, as the session's Enable collects them (`_startup_checks`).
  - **A fault never stops the mirror.** Its verdict lists every reason. The history is then dropped, and the consensus starts again from the next readings.
  - **Why restart after every fault:** after some faults a history cannot recover by itself.
    - A joint moved by hand more than `jump_max` from its last good angle makes every later frame bad.
    - A motor that restarts numbers its frames from 0 again, which reads as "went backwards" for good. Gate 3 power-cycles the motors.
    - While a fault persists (a hot, flagged or stale motor), the verdict lists the consensus's reasons, which are the same checks on each reading.
  - **Counting:** bad frames are counted from each history's `bad_total`, summed over restarts.
  - **Rejected:**
    - Flags computed by the mirror itself: a second definition of "plausible" that could disagree with the gate. The later safety monitor rules this out ("never its own checks").
    - Continuing with `FeedbackFault.history`, as the alerted hold does: the two cases above would show a fault forever.
- **D3. Read at 50 Hz, draw at 10 Hz, report at 1 Hz.**
  - **Reading:** one reading each `CONTROL_PERIOD_S`, on the schedule t0 + i·dt, so a jump or overspeed flag means what it means in a move. Read every 0.1 s, a correct 0.35 rad/s motion would move 0.035 rad between readings and show as a jump.
  - **Drawing:** every 5th cycle, because `display()` takes up to 36 ms.
  - **Overruns:** a cycle more than one period late counts as an overrun. The schedule is not moved: catching up only re-reads frames already judged (the same sequence number is not judged again), whereas in a move catching up would jump the target.
  - The cycle counts are private constants in `mirror.py`, with their reason.
- **D4. What is shown.**
  - **Drawn:** the raw reading, the `q_rad` that `read_state` returns, after the backend's own sign map from Inc 10. A joint moved by hand moves on screen at once. A reading with a non-finite angle is not drawn, and is counted.
  - **Each report:**
    - per joint: `q_rad`, `temp_c`, `age_s`, `seq`, `fault_flags` and bad frames;
    - the tool position `tcp_xyz_m` (from `fk_tcp`, when every angle is finite);
    - `check_target` on the reading ("inside the limits", or every reason);
    - the reasons of the latest reading that had any, with its time;
    - how many readings since the previous report had reasons;
    - cycles, overruns, restarts and untrusted cycles.
  - **Units:** SI, angles in rad as in the CSV, so a pose you note can be written into a CSV row unchanged.
  - **Rejected:** drawing the gate's last good angles, which lag a hand move until the consensus passes again; degrees.
- **D5. The drawn arm is the gate's model.** Pinocchio's `MeshcatVisualizer` draws the full URDF model with both fingers at 0, as `model.py` locks them. `full_model_q` places q by joint name.
  - **Meshes:** loaded from `--mesh-dir`, passed as Pinocchio's package directory (section 2).
  - **Missing folder:** a missing `mesh_dir` raises `FileNotFoundError` before any viewer starts, naming the folder and `data/README.md`.
  - **Tool frame:** `gripper_end` is drawn as axes (`displayFrames`).
  - **Rejected:**
    - A reduced 6-joint visual model in `model.py`: it would touch the safety model's loader for a display need.
    - A stick figure without meshes: at Gates 2 and 3 you judge the drawn arm against the real one.
- **D6. Pose preview, for Gate 2.** `--pose-rad Q1 ... Q6` (sim only) starts `SimArm` at that pose. Before the loop, `preview_pose` reports two checks, each passing or with every reason:
  - `check_target` on the pose;
  - `check_path` on the min-jerk path from the pose to `park_pose_rad`. This is the safe park's own check (8b R2), and Gate 2's condition.

  A refused pose is still drawn, so you can see why it is refused. Nothing is commanded.
- **D7. The command.** `hivelab mirror [--pose-rad Q1 ... Q6] [--duration-s S] [--mesh-dir DIR] [--hardware]`.
  - **Defaults:** the backend is `SimArm` on `time.monotonic`. `--mesh-dir` defaults to `data/robot_model/rebot_b601_rs/meshes` under the repository root, found as `runlog.py` finds it.
  - **`wait_until`:** sleeps, never spins (08a build note). It lives in `cli.py`, where Inc 12 reuses it.
  - **`--hardware`:** prints "MotorBridgeArm arrives in Inc 10; nothing was opened" and returns 2. It never falls back to the sim. `--pose-rad` together with `--hardware` is a usage error.
  - **Ending:** Ctrl-C or the end of `--duration-s` prints the summary and returns 0.
  - **Read failure:** an `ArmBackendError` from `read_state` prints the error and returns 1. There is nothing to stop, and a frozen view must not look live.
  - **Installing:** the entry point needs one `pip install -e .`.
  - **Rejected:** `python -m hivelab.mirror` alone, since Inc 12 adds `move-joints` to the same command.
- **Not in this step:** drawing the limits (survey item A5); the live safety monitor beside a running session (the later extension under Inc 9: one bus owner); `MotorBridgeArm` and closing its bus (Inc 10).

## 4. Steps (10-25 min Each)
1. **Meshes and command** (Gemini):
   - Check `git -C refs/code/reBot-DevArm rev-parse HEAD` is `7faab15...`.
   - Copy `Rebot_Arm_description/RS/meshes/` into `data/robot_model/rebot_b601_rs/meshes/`, and set the `data/README.md` row to fetched, with the date.
   - Write `cli.py` with argparse and the `--hardware` refusal (D7), add the `pyproject.toml` entry point, and run `pip install -e .`.
2. **Judge** (Gemini): `Verdict` and `MirrorJudge` (D2).
3. **Loop and report** (Gemini): `run_mirror`, `MirrorSummary`, the report text (D3, D4), and `preview_pose` (D6).
4. **View** (Gemini): `full_model_q` and `MeshcatArmView` (D5), wired into `main`.
   - Run it by hand on the sim at the park pose and at one pose that is refused.
   - Align the Inc 9 card in `../foundation.md` with D1-D7.
5. **Tests** (Gemini, since Claude built): `tests/test_mirror.py`. No test starts a MeshCat server; the view is replaced.
   - **Read-only:**
     - after `run_mirror` on a `SimArm` with `ManualClock` (every injected fault included), `command_log` is empty and `is_enabled` is false;
     - an AST scan finds no call named `enable`, `command_position` or `stop` in `mirror.py` or `cli.py`;
     - `main(["mirror", "--duration-s", "0.1"])` builds exactly one `SimArm` and returns 0;
     - `--hardware` returns 2 and builds neither a `SimArm` nor a view.
   - **The gate's verdict (D2):**
     - one implausible frame is a warning and stays trusted; two give `STOP_AND_ALERT`, then a restart, then trust again;
     - 75, 90 and 125 °C, fault flags and a paused motor each show the gate's reasons and never end the run;
     - hand-built `JointState` sequences for a joint left displaced, and for a sequence number reset to 0, recover once the readings agree;
     - each verdict's reasons equal what `check_state` or `start_feedback` say on the same readings;
     - `bad_frames` sums over restarts.
   - **Timing and drawing (D3, D4):**
     - with a `ManualClock` and a `wait_until` that advances it, `duration_s` gives the expected cycle count;
     - `show` gets exactly the reading's `q_rad` every 5th cycle, and is skipped and counted while an angle is NaN;
     - a slow `show` is counted as overruns.
   - **Model (D5):**
     - `full_model_q` on a mesh-free full model gives `fk_tcp`'s pose to 1e-12 over seeded poses, with the fingers at 0;
     - a missing `mesh_dir` raises `FileNotFoundError` naming it.
   - **Preview (D6):** a pose that passes and one refused by the task-space box give the gate's exact reasons; the path line counts the waypoints.
   - **Read failure:** `lose_bus` makes `run_mirror` raise `ArmBackendError` and `main` return 1.

**How we prove it works:**
- `pytest tests/test_mirror.py -q`;
- `pytest -q -m "not slow and not hardware"`;
- `ruff check .` and `ruff format --check .`;
- pre-commit on the staged files;
- by hand: `hivelab mirror --duration-s 10` opens MeshCat with the folded arm, and `hivelab mirror --pose-rad 0 0.3 0.5 0 0 0 --duration-s 10` shows that pose with the verdict lines of D6. (The draft's example, `0 0.5 -0.8 0 0.3 0`, is refused: joint 3 has `joint_position_min_rad` −0.02. It still serves as the refused case.)

## 5. Science-Critical
Yes. At Gate 2 you approve pose A in this view, and at Gate 3 you confirm the signs, the zero and the URDF against the real arm in it. The view could mislead in three ways:
- A drawn arm that is not the gate's model, with joints swapped or offset, would let you confirm wrong signs (D5).
- Flags from a rule other than the gate's would make the reading-quality counts at Gate 3 mean something else (D2).
- A `--hardware` flag that quietly showed the sim would show an arm that is not there (D7).

Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-18, `sci-review` sub-plan mode):

Verified zero new reference values needed (`tests/known_answers/robot_limits.csv` untouched; uses existing `feedback,*`, temperature ladder, joint/task-space/arm-clearance/gravity bounds, and `park_pose`), verified `refs/code/reBot-DevArm` is at `7faab1530837914ad58af5a159111f7781a6a2c5` matching `src/hivelab/assets/rebot_b601_rs/SOURCE.md` and `data/README.md`, verified SI units throughout (angles in rad matching CSV), verified read-only-by-construction design (`run_mirror` receives only `read_state`), verified `--hardware` fails closed (exit 2, never falls back to sim), and verified independent tests by Claude (`tests/test_mirror.py`, including AST read-only guard). Scope (~230 lines, ~1.5 sessions) is transparently justified by Gate 2 with a clear 300-line split trigger. Five minor build notes to apply during implementation:

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 D2 (lines 53–55, 98–103) | When `check_state` raises `FeedbackFault` (e.g., 2nd consecutive bad frame), the pre-fault `history.bad_total` is 1 while `FeedbackFault.history.bad_total` is 2; D2 does not say which to sum before dropping history, nor whether warmup readings (`len < feedback_startup_readings_min`) carry empty `reasons=()`. | At Gate 3, `bad_frames` counts implausible status frames on the real arm; summing the pre-fault history undercounts every fault-triggering bad frame by 1, and non-empty warmup `reasons` would inflate D4's "readings with reasons between reports" count. | Sum `FeedbackFault.history.bad_total` before dropping history on a `check_state` fault; return `Verdict(trusted=False, fault_class=None, reasons=())` during initial warmup before `feedback_startup_readings_min` readings arrive (incrementing only `untrusted_cycles`). |
| MINOR | §3 D5 (lines 80, 123–126) | `full_model_q` indexes joints by name and `MeshcatArmView` displays `TCP_FRAME`, but D5 does not state checking `model.existJointName(name)`, `joint.nq == 1`, `model.existFrame(TCP_FRAME)`, or `checked_joint_array(..., finite=True)`. | Pinocchio returns an out-of-range id instead of raising on a missing name, and continuous joints have `nq == 2`; silent mis-indexing at Gate 2 or Gate 3 could display a swapped or offset arm. | Validate `q_rad` with `checked_joint_array("q_rad", q_rad, finite=True)`, check `model.existJointName(name)` and `model.joints[jid].nq == 1` for every name in `JOINT_NAMES`, and check `model.existFrame(TCP_FRAME)` in `MeshcatArmView` (matching `robot/model.py`). |
| MINOR | §3 D3 & D7 (lines 107–111, 135–139) | `SimArm` delivers frame 0 at `t0 + 2 ms` (`sim.py:295–301`), so constructing `SimArm(clock=time.monotonic)` right before `run_mirror` causes cycle 0 at `t0` to read `q_rad=NaN, age_s=inf, seq=-1` (a spurious `not_drawn=1` and consensus failure); `duration_s` and callable validation in `run_mirror` are also unstated. | A clean sim run would spuriously report `not_drawn=1` and delay startup consensus; unvalidated `duration_s` (`0`, `-1`, `NaN`, `bool`) could behave unexpectedly. | In `cli.py`, construct `SimArm` before `MeshcatArmView` (or start cycle 0 after `0.5 * CONTROL_PERIOD_S` on sim); validate `duration_s` with `checked_real("duration_s", duration_s, positive=True)` when not `None`, plus callable/`RobotLimits` checks up front. |
| MINOR | §3 D6 & D7 (lines 130–141) | D6 says a refused `--pose-rad` is still drawn, but `SimArm(q_rad=...)` raises `ValueError` for `|q| > PROTOCOL_Q_MAX_RAD` (`4π`) or non-finite values, and `min_jerk_trajectory` raises `ValueError` on non-finite angles; `--hardware` must also short-circuit before `--mesh-dir` or view creation. | Out-of-protocol or `NaN` `--pose-rad` would crash with a traceback instead of a clean usage error; checking `--mesh-dir` before `--hardware` would raise `FileNotFoundError` instead of returning 2. | Check `--hardware` (and `--hardware` + `--pose-rad` conflict) before any mesh/arm/viewer work; validate `--pose-rad` as finite and catch `ValueError` from `SimArm`/`preview_pose` as a clean CLI error (exit 2). |
| MINOR | §4 step 1 (line 149) | Step 1 runs `pip install -e .` to register the `hivelab` console script. | Inside the conda-managed Windows environment (where `pinocchio` comes from `conda-forge` and PyPI has no Windows wheels), plain `pip install -e .` uses build isolation and network access. | Use `pip install --no-deps --no-build-isolation -e .` so only the editable entry point is registered offline without touching conda packages. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 5 MINOR — scientifically sound, read-only by construction, zero new limits, reuses the exact gate and URDF model; ready for human decisions on D1–D7, then approval.)*

## 6. Risks
- **Silent wrong answers:**
  - Meshes from another commit than the URDF would draw links that do not match the kinematics. Step 1 checks the commit.
  - A report that listed only the latest reading's reasons would hide a fault that came and went within a second. D4 also counts the readings with reasons between reports.
  - The mirror draws exactly what `read_state` returns, so on hardware a wrong sign map in Inc 10 shows as a wrong pose. That is what Gate 3 is there to catch, not a fault of the mirror.
- **What is lost by restarting (D2):**
  - while a fault lasts, the verdict comes from the consensus, not from `check_state`;
  - bad frames are not counted during a consensus;
  - the report shows the restarts and untrusted cycles, so this stays visible.
- **Drawing speed on Ubuntu** is unknown. Overruns are counted and shown. If they are frequent at Gate 3, lower the drawing rate.
- **For Inc 10:** `ArmBackend` has no close. Inc 10's sub-plan must switch active report off when the mirror ends, including on Ctrl-C and on a read failure.
- **Pose A has no home yet** (Gate 2, your decision): which file holds it for Inc 12's `--to A`. Not needed for this step.
- **Stop conditions:**
  - You reject D2: the mirror then needs a flag rule of its own, which the later safety monitor rules out.
  - You reject D5: Gates 2 and 3 then need another way to compare the model with the arm.
  - The build passes about 300 lines: split as described under "Estimated session".

## 7. Questions for Claude
(Left empty; the implementer fills it.)

## Review notes

- **R1 (2026-12-18 — Approval, D1–D7 + Pre-check):** Approved `09-mirror.md` (`D1–D7`) and all five `sci-review` pre-check minor notes (`60b84d5`); ready for Gemini to build (with the split trigger at ~300 lines if needed). **Applied** (Claude, in the build commit): D1-D7 and all five pre-check notes (progress.md, Inc 9, maps each note to the code). The build came to 565 lines, past the trigger; you chose to keep one step (2026-12-18).
- **R2 (2026-12-18 — D4 Display Units):** On the 1 Hz human-facing terminal report, show joint angles in **radians with degrees in parentheses** (e.g. `0.500 rad (28.6 deg)`), keeping radians primary and converting to degrees in one place at the human-facing edge (`AGENTS.md`). **Applied:** `_angle_text` in `mirror.py` is the one conversion, used only by the report.
- **R3 (2026-12-18 — Survey Item A5 Limits Overlay):** Include the **toggleable safety-limits overlay** in MeshCat right now in Step 09 (or split into 9b if the build passes ~300 lines): translucent task-space box, `task_space_base_keepout_radius_m` keep-out cylinder, `task_space_reach_max_m` reach cylinder, and `arm_clearance_joint_z_min_m` floor plane, built once at startup directly from `RobotLimits` (never hardcoded, zero 10 Hz per-frame cost), grouped under `limits/` in MeshCat's browser Scene tree and toggleable via `--show-limits` / `--no-limits` CLI flag (default on; visual aid only — `check_target`/`check_path` remains the sole authority). **Applied:** `draw_limits` in `mirror.py`. The reach and keep-out cylinders span the tool's height range `task_space_z_min_m` to `task_space_z_max_m`, as the box does. The floor plate is 1 mm thick and twice `task_space_reach_max_m` wide, display sizes only.
- **R4 (2026-12-18 — Fresh-Machine / Ubuntu Asset Discovery):** In Step 09 step 1, add copy-pasteable Ubuntu/bash fetch commands in `data/README.md` for `data/robot_model/rebot_b601_rs/meshes/` (pinned to `Seeed-Projects/reBot-DevArm` commit `7faab1530837914ad58af5a159111f7781a6a2c5`) with a rule to document every future untracked runtime asset there, and add a short **"Fresh machine / Ubuntu setup"** block to `AGENTS.md` (auto-loaded by both Gemini and Claude via `@AGENTS.md` in `CLAUDE.md`) pointing to `environment.yml`, `data/README.md`, and `refs/README.md`. **Applied:** a "Fetching on a fresh machine" section in `data/README.md`, with the bash commands, the commit and file-count checks and the rule for new assets; a "Fresh machine / Ubuntu setup" section in `AGENTS.md`, plus the `pip install --no-deps --no-build-isolation -e .` line under Commands.
