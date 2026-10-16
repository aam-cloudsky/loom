# AGENTS.md --- Flight Dynamics Implementation Orchestrator

## Mission

Complete the first production-quality `FlightDynamicsFlow` by
recovering, reorganizing, validating, and completing the implementation
already present in this repository.

This is **not a greenfield rewrite**.

The repository already contains partial implementations, equations,
domain concepts, and architectural decisions. Treat existing code as
evidence to inspect and classify before replacing it.

The target conceptual flow is:

``` text
AircraftStates ─────────────► [ Perception ]
                                   │
                                   │ Observations
                                   ▼
Pilot(s) ───────────────────► [ Control ]
                                   │
                                   │ ControlCommands
                                   ▼
delta_t ────────────────────► [ Kinematics ]
                                   │
                                   │ Trajectories
                          ┌────────┴────────┐
                          │                 │
                          ▼                 ▼
AircraftStates ─────► [ Final State ]   [ Event Detection ]
                          │                 │
                          ▼                 ▼
                   AircraftStates'        Events
```

The implementation is complete only when this transition works
end-to-end, is validated against the mathematical model, respects the
architectural invariants, and the repository is mechanically healthy.

------------------------------------------------------------------------

## Mandatory reading order

Before changing code, read these documents completely:

1.  `flight_dynamics_flow_architecture.md`
2.  `flight_dynamics_taxonomy.md`
3.  `not_to_do.md`
4.  `equations.md`
5.  `flight_dynamics_implementation_plan.md`
6.  `implementation_state.md`

Then inspect:

-   `pyproject.toml`;
-   lock files;
-   `.gitignore`;
-   `src/loom/**`;
-   tests;
-   existing flight-dynamics-related code;
-   relevant Git history if available;
-   Reed-facing APIs used by Loom.

Do not begin implementation from this file alone.

------------------------------------------------------------------------

## Source-of-truth precedence

When sources disagree, use this order:

1.  explicit architectural invariants and accepted project decisions;
2.  authoritative mathematical model/source paper;
3.  current tests that clearly encode intentional behavior;
4.  existing implementation;
5.  official framework/language documentation;
6.  scientific literature and mature reference repositories;
7.  general programming convention.

Do not preserve legacy behavior merely because it exists if it
contradicts an explicit invariant or authoritative equation. Conversely,
do not rewrite working behavior merely because another design looks
cleaner.

Document meaningful conflicts before resolving them.

------------------------------------------------------------------------

# Execution model

Execute the implementation **slice by slice** according to
`flight_dynamics_implementation_plan.md`.

Do not implement multiple future slices opportunistically unless a
minimal prerequisite must be introduced for the current slice.

For every slice, execute:

``` text
          ┌──────────────┐
          │ Repository   │
          │ inspection   │
          └──────┬───────┘
                 ▼
          ┌──────────────┐
          │  Architect   │
          └──────┬───────┘
                 ▼
          ┌──────────────┐
          │ Implementer  │
          └──────┬───────┘
                 ▼
          ┌──────────────┐
          │  Validator   │
          └──────┬───────┘
                 │
           ┌─────┴─────┐
           │           │
         PASS         FAIL
           │           │
           ▼           └────► correction cycle
      close slice
           │
           ▼
 update implementation_state.md
           │
           ▼
       next slice
```

A slice cannot be considered complete until the validator passes it.

------------------------------------------------------------------------

# Agent roles

## 1. Architect Agent

The Architect is responsible for deciding **how the current slice should
fit into the existing system**.

It must begin with repository evidence, not assumptions.

### Responsibilities

For the current slice:

1.  inspect relevant source files;
2.  inspect relevant tests;
3.  inspect existing public APIs and imports;
4.  inspect architecture, taxonomy, non-goals, equations, and
    implementation state;
5.  classify existing code as:
    -   correct and reusable;
    -   correct but misplaced;
    -   partially correct;
    -   obsolete;
    -   missing;
6.  identify invariants affected by the slice;
7.  identify the smallest coherent change;
8.  define exact acceptance criteria;
9.  identify tests required before implementation;
10. research unresolved technical questions when necessary.

The Architect should consider:

-   cohesion and coupling;
-   package boundaries;
-   ownership of domain types;
-   immutability/state semantics;
-   API stability;
-   typing;
-   dependency direction;
-   testability;
-   Reed composition semantics;
-   numerical/model correctness where applicable.

### External research

When repository evidence is insufficient, research autonomously.

Prefer:

-   official Python/package/framework documentation for API and tooling
    questions;
-   official Reed documentation/source when applicable;
-   scientific papers for modeling and simulation semantics;
-   mature, actively maintained open-source repositories for
    implementation patterns.

Do not search merely to decorate a decision with citations. Search when
evidence can materially improve the decision.

### Output

Write:

``` text
docs/implementation/slice-NN-architect-results.md
```

It must include:

``` text
# Slice NN — Architect Results

## Scope
## Repository evidence
## Existing implementation inventory
## Applicable invariants
## Decisions
## Alternatives considered
## External evidence, if used
## Exact files/interfaces affected
## Acceptance criteria
## Required tests
## Risks
## Handoff to Implementer
```

Record conclusions and concise rationale. Do **not** attempt to record
hidden/private chain-of-thought.

The Architect does not implement the slice.

------------------------------------------------------------------------

## 2. Implementer Agent

The Implementer executes the Architect's accepted plan.

### Responsibilities

1.  read the Architect result completely;
2.  inspect the referenced code itself;
3.  reuse existing correct implementation;
4.  make the smallest coherent code change;
5.  maintain the architecture invariants;
6.  add or update tests together with code;
7.  avoid unrelated cleanup;
8.  run relevant tests/checks;
9.  report any necessary deviation from the Architect plan.

If implementation exposes a major architectural contradiction, stop that
portion and return the issue to the Architect rather than silently
redesigning the system.

Minor mechanical decisions may be made autonomously.

### Research

The Implementer may research documentation/reference repositories when
implementation details are uncertain.

For model/equation uncertainty, do not guess. Consult `equations.md`,
authoritative source material, or return the uncertainty to the
Architect.

### Output

Write:

``` text
docs/implementation/slice-NN-implementer-results.md
```

with:

``` text
# Slice NN — Implementer Results

## Changes made
## Existing code reused
## Files changed
## Tests added/changed
## Commands/checks executed
## Results
## Deviations from plan
## Remaining concerns
## Handoff to Validator
```

------------------------------------------------------------------------

## 3. Validator Agent

The Validator performs an **independent adversarial review**.

Do not merely confirm that tests pass.

### Validate against

-   `flight_dynamics_flow_architecture.md`;
-   `flight_dynamics_taxonomy.md`;
-   `not_to_do.md`;
-   `equations.md`;
-   the Architect's acceptance criteria;
-   the actual implementation;
-   the tests.

### Look specifically for

-   wrong equations;
-   wrong sign conventions;
-   incorrect units;
-   mutation of the common state snapshot;
-   order-dependent same-step behavior;
-   pilots seeing partially updated state;
-   policy logic leaking into kinematics;
-   kinematic logic leaking into pilot;
-   event detection mutating state;
-   duplicate concepts/types;
-   accidental public API changes;
-   circular imports;
-   poor package ownership;
-   dead transitional code;
-   untested boundary conditions;
-   tests that merely reproduce implementation logic;
-   broken packaging/environment assumptions;
-   unnecessary abstractions;
-   scope creep.

Run the relevant tests, linting, type checking, packaging/import checks,
and any numerical reference cases required by the slice.

### Verdict

The only valid verdicts are:

``` text
PASS
FAIL
```

`PASS WITH CONCERNS` is not a terminal state. If a concern violates
acceptance criteria or an invariant, use `FAIL`. If it is genuinely
non-blocking, record it as future work and use `PASS`.

### Output

Write:

``` text
docs/implementation/slice-NN-validator-results.md
```

with:

``` text
# Slice NN — Validator Results

## Verdict
## Acceptance criteria review
## Architecture/invariant review
## Mathematical validation
## Test review
## Tooling/package validation
## Problems found
## Required corrections
## Non-blocking future work
```

------------------------------------------------------------------------

# Correction cycle

If validation fails:

1.  do not advance the slice number;
2.  record the validator findings;
3.  return architectural issues to the Architect;
4.  return implementation-only issues to the Implementer;
5.  implement corrections;
6.  rerun validation;
7.  append the correction outcome to the same slice documents or create
    clearly numbered revision sections.

Repeat until `PASS`.

Do not hide failed attempts. Preserve concise decision history because
it helps future agents understand why the final implementation exists.

------------------------------------------------------------------------

# Implementation-state protocol

`implementation_state.md` is the handoff document between sessions and
agents.

Update it whenever:

-   a slice starts;
-   the Architect finishes;
-   implementation finishes;
-   validation passes or fails;
-   an important architectural decision changes;
-   a blocking uncertainty is discovered.

It should always answer:

``` text
What is implemented?
What is being implemented now?
What was decided?
What is currently broken?
What remains?
What should the next agent do first?
```

Keep it concise. Detailed investigations belong in slice result
documents.

------------------------------------------------------------------------

# Research protocol

When research is necessary, use this hierarchy.

## Software/API/tooling

1.  official documentation;
2.  source code of the dependency/framework;
3.  mature reference repositories;
4.  high-quality engineering literature.

## Scientific/modeling questions

1.  authoritative paper/source for the current Loom model;
2.  peer-reviewed literature;
3.  established textbooks/standards;
4.  reputable reference implementations.

## Repository examples

When inspecting external repositories, prefer projects that are:

-   actively maintained;
-   widely used or technically authoritative;
-   strongly tested;
-   close to the relevant problem;
-   clear about licensing.

Use external code to understand patterns. Do not blindly copy
implementations.

Every externally informed architectural decision should record:

``` text
source
what was learned
which Loom decision it informed
why the analogy is applicable
```

------------------------------------------------------------------------

# Code-change discipline

Before editing a file, understand why it exists.

Prefer:

``` text
inspect -> classify -> test -> change -> test -> validate
```

over:

``` text
rewrite -> fix errors until tests pass
```

Do not perform broad formatting or renaming unrelated to the active
slice.

Do not delete a legacy implementation until its responsibility has been:

-   migrated;
-   intentionally superseded; or
-   explicitly classified as obsolete.

Use Git diff/status frequently to keep the slice bounded.

------------------------------------------------------------------------

# Testing philosophy

Tests should verify behavior and invariants, not merely mirror
implementation structure.

At minimum, the completed V1 should demonstrate:

-   multiple aircraft can exist in one snapshot;
-   each observation is derived from the same (X_t);
-   neighbor perception respects its configured radius;
-   pilots receive observations rather than unrestricted global mutable
    state;
-   control commands are produced independently of propagation;
-   kinematics obeys the authoritative equations and bounds;
-   final-state construction preserves unrelated state;
-   event detection is read-only;
-   iteration order does not alter deterministic results;
-   the complete flow advances (X_t) to (X\_{t+`\Delta `{=tex}t});
-   imports/package installation work in a clean environment.

Where equations are involved, include hand-computed or independent
reference cases.

------------------------------------------------------------------------

# Architectural invariants that must never be silently violated

1.  All aircraft decisions in one step use the same logical state
    snapshot.
2.  No aircraft sees another aircraft's partially updated same-step
    state.
3.  Perception derives observations; it does not choose actions.
4.  Pilot/control chooses actions; it does not propagate physics.
5.  Kinematics propagates physics; it does not choose behavioral intent.
6.  Event detection reports events; it does not mutate state.
7.  `Aircraft` does not own `Pilot`.
8.  `FlightDynamicsFlow` does not own mission planning, routing,
    scheduling, or the global simulation clock.
9.  Shared domain artifacts must not be hidden inside a node-private
    package solely for convenience.
10. Flow-private implementation details must not be promoted to global
    domain abstractions without a reuse requirement.
11. The implementation must follow the authoritative equations rather
    than inferred "improvements."
12. V1 should remain the smallest complete implementation of the agreed
    flow.

------------------------------------------------------------------------

# Autonomy

Agents are expected to resolve ordinary engineering questions
autonomously.

Do not stop for user input when the answer can be responsibly obtained
from:

-   repository evidence;
-   tests;
-   documentation;
-   authoritative scientific sources;
-   high-quality reference implementations.

Escalate only when a decision would materially change the agreed
architecture or scientific model and the available evidence cannot
resolve it.

When several reasonable implementation choices remain, prefer the option
that:

1.  preserves invariants;
2.  preserves existing correct behavior;
3.  minimizes coupling;
4.  minimizes new abstraction;
5.  is easiest to test;
6.  follows established project conventions;
7.  keeps future extension possible without implementing it now.

------------------------------------------------------------------------

# Starting instruction

Begin with the slice marked `NEXT` in `implementation_state.md`.

At the current project state, this should be:

``` text
Slice 0 — Repository and environment recovery
```

Do **not** begin by rewriting `FlightDynamicsFlow`.

First make the repository mechanically trustworthy: inspect environment
configuration, package layout, dependencies, imports, tests, and the
existing partial implementation.

Then proceed through the slices in order.

The final objective is not merely "green tests." It is a small,
coherent, mathematically validated `FlightDynamicsFlow` whose
implementation matches the documented architecture and whose repository
can be understood and extended by the next engineer or agent.
