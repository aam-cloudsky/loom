# Loom: test categories

**Status:** current (decision A4, 2026-10-17; see `decisions.md`).

**The principle:** *verification* asks whether the software implements the specified equations and rules; *validation* asks whether the model produces the behavior we want to represent. A failed validation is a result, not a bug. Loom must represent *when and why* unsafe situations happen, not hide them, so experimental outcomes never gate the test suite.

| Category | What it checks | Where | Gates the suite? |
|---|---|---|---|
| **Unit** | Contracts, equations, invariants and known cases, each against an independent oracle where one exists | `tests/test_*.py` (unmarked) | yes |
| **Regression** | Recorded outcomes do not change unintentionally: the pre-registered pass/fail outcomes of X1, X2 (both cases) and X3 (both schemes, both cases) | `@pytest.mark.regression` in `tests/test_examples.py` | yes; an intentional change updates the snapshot and records why in `decisions.md` |
| **Golden master (manual)** | Bit-identity of trajectories (G6) | scripts and `.npz` files kept outside the repository, in `references/` | no: run by hand before each model commit; not part of the suite |
| **Acceptance** | Functional requirements that hold by construction on a scenario (FR-S1 occupancy cap, observers do not mutate state) | `tests/test_acceptance.py`, `@pytest.mark.acceptance` | yes |
| **Experiment** | Scientific results, including violations and infeasible situations | `examples/*/run.py`, reports in `examples/*/output/` and `references/` | **no**: criteria are fixed before running, then evaluated and reported |

Select one category with `pytest -m acceptance` or `pytest -m regression`.

**Limit of the snapshots:** they pin pass/fail outcomes, not values. A measured value can drift while staying on the same side of its threshold. Value drift is caught by the golden master (trajectories) and by reading the experiment reports.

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
