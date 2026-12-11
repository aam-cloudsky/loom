# Loom: test categories

**Status:** current (decision A4, 2026-10-17; see `decisions.md`).

**The principle:** *verification* asks whether the software implements the specified equations and rules; *validation* asks whether the model produces the behavior we want to represent. A failed validation is a result, not a bug. Loom must represent *when and why* unsafe situations happen, not hide them, so experimental outcomes never gate the test suite.

| Category | What it checks | Where | Gates the suite? |
|---|---|---|---|
| **Unit** | Contracts, equations, invariants and known cases, each against an independent oracle where one exists | `tests/test_*.py` (unmarked) | yes |
| **Regression** | Recorded outcomes do not change unintentionally: the pre-registered pass/fail outcomes of X1, X2 (both cases) and X3 (both schemes, both cases); the recorded safety counts of a short M3 level (`test_m3_flow_short_demand_level_outcomes`) | `@pytest.mark.regression` in `tests/test_examples.py` | yes; an intentional change updates the snapshot and records why in `decisions.md` |
| **Golden master** | Bit-identity of trajectories (G6): positions and velocities of every active aircraft and every reference, sampled once per decision boundary, plus the floor intrusion and overlap events. Scenarios: X1, X2 (both cases), X3 (both schemes), and M3 under saturated demand for 120 s | `tests/golden/<platform tag>/` (`.npz` files and `manifest.json`), checked by `tests/test_golden.py` (`@pytest.mark.slow`, `@pytest.mark.regression`), recorded with `tools/record_golden.py` | yes, on a platform with recorded goldens; skipped with a message elsewhere. An intentional change re-records them with `uv run python tools/record_golden.py` and records why in `decisions.md` |
| **Acceptance** | Functional requirements that hold by construction on a scenario (FR-S1 occupancy cap, observers do not mutate state) | `tests/test_acceptance.py`, `@pytest.mark.acceptance` | yes |
| **Experiment** | Scientific results, including violations and infeasible situations | `examples/*/run.py`, reports in `examples/*/output/` and `references/` | **no**: criteria are fixed before running, then evaluated and reported |

Select one category with `pytest -m acceptance` or `pytest -m regression`.

**Historical mode (D-29):** the masters were recorded before landing at the droneport (D-29). `tests/golden.py` runs them with `landing=False` (`historical_landing`), so they keep checking every other part of the physics bit for bit; the landing rule is checked by `tests/test_landing.py`.

**Platform of the golden masters:** bit identity holds only on the same platform. The tag is `<sys.platform>-<machine>-py<major>.<minor>-numpy<version>`, for example `linux-x86_64-py3.13-numpy2.5.3`. The manifest keeps, for each scenario, the Loom commit and date of its recording, whether the model or the examples had uncommitted changes, its sample count and event counts, and the SHA-256 of its file. Skip the slow tests with `pytest -m "not slow"`.

**Limit of the snapshots:** they pin pass/fail outcomes, not values. A measured value can drift while staying on the same side of its threshold. The golden master catches that drift in the trajectories of its scenarios, but only on a platform with recorded goldens. Elsewhere it is skipped, and value drift is caught only by reading the experiment reports. Quantities outside the samples, such as accelerations and states between decision boundaries, are not pinned either.

## Continuous integration

Every pull request, and every push to `main`, runs `.github/workflows/ci.yml` (issues 14 and 25), with no secret:

- **Linux, Python 3.12 and 3.14:** `uv sync --locked --group dev --extra experiments --extra service` (which also builds the physics engine `rust/loom_kernel`, D-33), then `uv run ruff check src tests examples`, `uv run mypy`, `uv run pytest` and, on 3.12, `cargo test` of the kernel. Each check runs even when an earlier one fails, so one run reports every problem. The six golden-master tests skip there.
- **macOS on Apple silicon, Python 3.14:** the golden masters (`tests/test_golden.py`). The job first checks that the platform tag of the runner has recorded masters, and fails if it has none, so the golden tests cannot pass by skipping. On 2026-12-05 the runner reproduced the masters recorded on the Mac bit for bit.

Not covered: the viewer test (pygame is not installed), the experiments of `examples/*/run.py`, and other platforms. A golden failure on the runner with no change to the model means that the platform changed (numpy, Python or the runner image): check on the Mac before recording anything again.

## Examples

**Positive, an acceptance test.**
"A blocked lane never holds more than N_av missions" (`test_fr_s1_a_blocked_lane_never_holds_more_than_n_av`). It holds by construction of admission (A1), whatever the traffic does. If it fails, the code is wrong.

**Negative, not an acceptance test.**
"X3: the aircraft keeps a positive clearance to the obstacle". This is a property of the scenario's physics: an obstacle that appears too close for b_max makes it fail with correct code. It is an experiment criterion, and its recorded outcome is a regression snapshot.

**Positive, a regression snapshot.**
X1's seven criteria are all `True` at commit `8e71177`. A change that flips one fails the suite. The author then either fixes the regression, or, if the change is intended, updates the snapshot and records the reason.

**Negative, a regression gap.**
Asserting only that a criterion's `passed` field is `True`, `False` or `None`. The suite stays green while X1 silently starts failing (the second external review, point 6).

**Positive, an experiment.**
The blocked-corridor probe (A0) shows a compliant lead aircraft pushed 6 m ahead of its stopped reference by the repulsion of the aircraft behind it, ending 1.17 m from the obstacle. This is reported as a result: an airspace loss of separation with a known cause.

## Trade-offs

**Gain:**
- the suite protects the software without forbidding the model from showing unsafe outcomes;
- outcome changes are still caught (regression).

**Cost:**
- every intentional model change that moves an experiment outcome must update a snapshot and record why;
- scientific failures do not stop development by themselves, so reading the experiment reports is part of reviewing a change.
