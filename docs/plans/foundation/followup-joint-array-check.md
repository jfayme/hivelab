# Follow-up: one shared check for per-joint arrays

- **Master plan:** `../foundation.md` (cleanup; no increment of its own)
- **Progress and approval:** `./progress.md`
- **Requested:** by you on 2026-12-16, after Claude noted five copies of the same input check (Inc 6 build notes).
- **Estimated session:** about 45 min (build about 20 min, tests about 25 min)
- **Approved:** by you on 2026-12-16 (D1-D3). Built in `6dc532e`.

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation`. Brief: not needed; Claude read the five copies directly.
- **Order:** after Gemini's Inc 6 tests and together with the step 5a follow-up. Both change `gate.py`, so Claude builds both in one session (two commits) and Gemini tests both in one session.

## 1. Goal
Replace five copies of the same per-joint input check with one function, so the rule "six real numbers, never bool or text" is written, and can be fixed, in one place.

## 2. Known Answers Needed
None. Behaviour stays the same, apart from the stricter cast in D2.

The five copies, each checking the value type (`TypeError`) and then the shape (6,) (`ValueError`):

| Copy | Then the caller... |
| --- | --- |
| `_read_only_copy` in `hivelab.arm.backend` (`JointState`) | casts with `casting="safe"` (integer fields: integers only), makes it read-only; NaN allowed (an unseen motor) |
| `_checked_q` in `hivelab.robot.model` | requires finite values (`ValueError`) |
| per-joint loop in `RobotLimits.__post_init__` (`hivelab.safety.limits`) | makes it read-only; finiteness goes into the contradiction list |
| `_checked_joint_array` in `hivelab.safety.gate` | NaN or inf becomes a `SafetyViolation` |
| `_checked_angles` in `hivelab.motion.trajectory` | requires finite values (`ValueError`) |

## 3. Design Decisions (approved 2026-12-16)
- **D1. One public function, `checked_joint_array(name, values, *, integer=False) -> np.ndarray`, in `hivelab.arm.backend`, next to `N_JOINTS`.** It accepts integer or float values (only integers when `integer=True`), refuses bool, text, object and complex values with `TypeError` and any shape but (6,) with `ValueError`, and returns a new float64 (or int64) copy. Finiteness and read-only stay with each caller, because they differ (table above). `_checked_q` in the model stays as a three-line wrapper (shared check plus finiteness), since three model functions call it. Rejected: a new module `hivelab/joints.py`, which would move `N_JOINTS` and need re-exports, more churn for one function; and one function per caller variant, which keeps the duplication.
- **D2. `casting="safe"` everywhere**, as `JointState` already does. The other four copies used a plain `astype`, which quietly rounds a long-double array (`np.longdouble`, 80-bit on Linux) to float64. With the shared check that input raises `TypeError`, so the check fails closed. No caller passes long doubles; on Windows `np.longdouble` is float64, so nothing changes there.
- **D3. Messages unchanged:** `"{name} must hold real numbers, got dtype ..."`, `"{name} must hold integers, got dtype ..."`, `"{name} must have shape (6,), got ..."`. No test matches on them, but logs and readers keep the same wording.
- **New dependency:** `hivelab.robot.model` imports from `hivelab.arm.backend`. There is no cycle: `backend` imports nothing from hivelab.

## 4. Steps
1. **[Claude] Shared check** (one commit, about 30 lines added and 50 removed): add `checked_joint_array` to `backend.py`; use it in `JointState`, `_checked_q`, `RobotLimits.__post_init__`, `gate.py` and `trajectory.py`; delete the four private copies.
   Proof: the existing tests pass unchanged (`pytest -q -m "not slow and not hardware"`), plus `ruff check .`, `ruff format --check .` and pre-commit.
2. **[Gemini] Tests** of `checked_joint_array` in `tests/test_backend_contract.py`:
   - an int list and a float array give float64 copies, and changing the input afterwards does not change the result;
   - with `integer=True`, an int32 array gives int64, while float, uint64 and bool arrays raise `TypeError`;
   - bool, string, object and complex arrays raise `TypeError`; shapes (5,), (6, 1) and () raise `ValueError`;
   - a `np.longdouble` array raises `TypeError` where `np.longdouble` differs from float64 (skip the test elsewhere, with the reason);
   - the result is writeable (each caller decides on read-only).

## 5. Science-Critical
No new science: no limit, comparison or unit changes. It touches the input checks of the gate and the limits loader, so the existing gate, limits, model, trajectory and backend tests must all pass unchanged. It is built on `sci-foundation` and covered by the next step's sci-review.

## 6. Risks
- **A caller loses a check it had.** Each caller keeps its own finiteness and read-only steps (table); the existing tests cover each of them.
- **Long-double input now fails** (D2). This is intended, and fails closed.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
