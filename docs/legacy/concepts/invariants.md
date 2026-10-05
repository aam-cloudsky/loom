# Architectural Invariants

## 1. Purpose

This document defines the architectural invariants of Loom.

An invariant is a property that must remain true across implementations, domain models, and architectural evolution unless explicitly revised through an architectural decision.

Detailed definitions of the terminology used here are provided in [`taxonomy.md`](taxonomy.md).

---

## 2. Domain and Modeling

### INV-01 — Entity and computation are distinct

A domain Entity MUST NOT be identified with a Reed Node.

```text
Entity ≠ Node
```

An Entity represents something in the modeled domain. A Node represents computation.

---

### INV-02 — State and behavior are separated

State MUST represent information and MUST NOT own the behavior responsible for its own simulation evolution.

```text
State = data
Model = transformation
```

---

### INV-03 — Models transform State

Behavior that determines how modeled information is produced or evolves MUST be represented conceptually as a Model.

```text
Inputs ──► Model ──► State
```

---

### INV-04 — Models do not own persistent simulation State

Persistent domain State MUST NOT be hidden inside Model implementations.

State required across simulation transitions must remain explicitly represented by the simulation model.

---

## 3. Loom–Reed Boundary

### INV-05 — State maps to Artifact

State participating in the Reed computational dependency graph MUST be represented through an Artifact boundary.

```text
State ──► Artifact
```

Not every State is required to have its own Artifact.

---

### INV-06 — Model maps to Node

A Model represented as an independent computation in Reed MUST be implemented through a Node.

```text
Model ──► Node
```

Not every internal mathematical operation is required to become an independent Node.

---

### INV-07 — Reed owns computational execution semantics

Loom MUST NOT duplicate Reed mechanisms for dependency resolution, propagation, execution lifecycle, or scheduling.

Loom defines simulation semantics; Reed provides computational execution infrastructure.

---

### INV-08 — Artifact producer uniqueness is preserved

Loom MUST respect Reed's current unique-producer semantics for Artifacts.

When multiple domain instances share the same State type, Loom may expose them through an aggregate or collection Artifact.

---

## 4. Dependency Semantics

### INV-09 — Computational dependencies are explicit

Information whose change may affect the output of a Model MUST be represented as an explicit computational dependency when that relationship is relevant to propagation.

Hidden mutable dependencies MUST NOT determine Model output.

---

### INV-10 — Artifact boundaries are semantic

Artifacts MUST represent meaningful information boundaries.

Implementation details, temporary variables, or individual mathematical expressions MUST NOT automatically become Artifacts.

---

### INV-11 — Node boundaries are semantic

Nodes MUST represent meaningful computational transformations.

The computational graph MUST NOT become a direct transcription of functions, methods, or mathematical equations solely because those implementation units exist.

---

## 5. Temporal Semantics

### INV-12 — Simulation time is independent of execution time

Simulation time MUST NOT be derived from the wall-clock duration required to execute Models.

```text
simulation time ≠ execution time
```

---

### INV-13 — Time has a single simulation authority

Individual Models MUST NOT independently advance simulation time.

Temporal progression is controlled by Loom's simulation mechanism.

---

### INV-14 — Temporal recurrence is not structural dependency

Evolution from:

```text
State(t)
```

to:

```text
State(t + Δt)
```

MUST NOT require representing temporal recurrence as an artificial structural cycle in the Reed dependency graph.

---

### INV-15 — Models observe temporally consistent inputs

Models participating in the same simulation transition MUST observe State corresponding to a consistent temporal context.

Execution order MUST NOT accidentally change the temporal semantics of the modeled system.

---

### INV-16 — Next State is not prematurely observable

State produced for the next simulation instant MUST NOT become the current simulation State before the temporal transition is complete.

Conceptually:

```text
Snapshot(t)
     │
   compute
     │
     ▼
Candidate State(t + Δt)
     │
   commit
     │
     ▼
Snapshot(t + Δt)
```

---

## 6. Composition

### INV-17 — Complexity is handled through composition

Complex behavior SHOULD be decomposed into explicit States and Models rather than accumulated inside increasingly stateful domain objects.

---

### INV-18 — Model composition preserves boundaries

A composite Model MUST preserve explicit inputs and outputs at its external boundary even when internally implemented through multiple Models or a Reed Flow.

```text
Inputs
  │
  ▼
Composite Model
  │
  ▼
Outputs
```

Internal decomposition MUST NOT introduce hidden dependencies across the composite boundary.

---

## 7. Collections and Identity

### INV-19 — Collections preserve domain identity

Using a collection Artifact MUST NOT erase the identity of the individual domain States contained within it.

```text
AircraftStates
├── State<AC-001>
├── State<AC-002>
└── State<AC-003>
```

---

### INV-20 — Computational aggregation does not imply domain aggregation

Grouping multiple States into one Artifact is a computational decision.

It MUST NOT imply that the represented Entities constitute a single Entity.

---

## 8. Architectural Boundary

Together, these invariants establish the fundamental separation:

```text
                LOOM

       Domain          Modeling
         │                │
      Entity        State / Model
                          │
──────────────────────────┼────────────────────────
                          │
                         REED
                          │
                   Artifact / Node
                          │
                         Flow
```

Loom owns the semantics of the modeled system.

Reed owns the mechanisms used to execute its computational dependencies.