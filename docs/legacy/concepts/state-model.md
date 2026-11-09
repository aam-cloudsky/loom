# State and Model Semantics

## 1. Purpose

Loom represents dynamic systems through explicit separation between **Entities**, **States**, and **Models**.

This document defines the semantics of these concepts and how they map onto Reed's computational abstractions.

The fundamental distinction is:

```text
Entity   → what exists
State    → what is known about it
Model    → how state is produced or transformed
```

When represented computationally through Reed:

```text
Loom State  ──represented as──> Reed Artifact
Loom Model  ──implemented as──> Reed Node
Model composition ────────────> Reed Flow
```

This separation is a core modeling principle of Loom.

---

## 2. Entity

An **Entity** represents something that exists in the modeled domain.

Examples may include an aircraft, corridor, facility, package, or airspace region.

An Entity provides **identity and domain meaning**.

It does not define how the simulation evolves and should not be responsible for performing its own state transitions.

Conceptually:

```text
Entity
  │
  │ described by
  ▼
State
```

An Entity may exist independently of whether its complete state is currently represented by a Reed Artifact.

This distinction is important because Loom's domain model and Reed's computational graph are related, but they are not the same structure.

---

## 3. State

A **State** is a representation of information that is valid for a particular simulation context or instant.

For an Entity $begin:math:text$e$end:math:text$, its state at time $begin:math:text$t$end:math:text$ can be represented as:

$begin:math:display$
x\_e\(t\)
$end:math:display$

State contains **data**, not the behavior responsible for changing that data.

For example:

```text
Entity
  │
  ▼
State(t)

Aircraft
  │
  ▼
position
velocity
acceleration
heading
```

A State should answer:

> What is true about the modeled system at this simulation instant?

It should not answer:

> How should the system evolve?

The latter belongs to a Model.

---

## 4. Model

A **Model** represents a transformation that produces State.

Conceptually:

```text
Inputs
  │
  ▼
Model
  │
  ▼
State
```

For a dynamic system:

$begin:math:display$
x\_\{t\+\\Delta t\} \= f\(x\_t\, u\_t\, e\_t\, \\Delta t\)
$end:math:display$

where:

- $begin:math:text$x\_t$end:math:text$ represents previous state;
- $begin:math:text$u\_t$end:math:text$ represents control or reference inputs;
- $begin:math:text$e\_t$end:math:text$ represents relevant external state;
- $begin:math:text$\\Delta t$end:math:text$ represents temporal progression;
- $begin:math:text$f$end:math:text$ is the Model.

Therefore:

```text
State(t)
   │
   ├─────────────┐
   │             │
   ▼             ▼
 Model ◄──── External State
   ▲
   │
   Δt
   │
   ▼
State(t + Δt)
```

Models contain **transformations**.

They should not become containers for persistent domain state.

---

## 5. State and Model Are Different Structures

A common modeling mistake is to place both State and the mechanisms that transform it inside the same domain object.

For example:

```text
Aircraft
├── position
├── velocity
├── mission
├── update_position()
├── compute_guidance()
├── follow_leader()
├── enter_corridor()
└── update_mission()
```

This progressively turns an Entity into the entire simulation surrounding it.

Loom instead separates these concerns:

```text
                 Entity
                    │
                    ▼
                  State
                    ▲
                    │
             produced by
                    │
                  Model
```

As the system becomes more complex, additional Models and States can be introduced without continuously increasing the responsibilities of the Entity.

---

## 6. State Is Not Necessarily Entity State

Not every State needs to correspond directly to one Entity.

State represents information required by the computational model.

For example:

```text
Entity State
Reference State
Operational State
Environmental State
Aggregate State
Derived State
```

A velocity reference, traffic condition, queue state, or environmental condition may all be valid States even though they do not represent the complete state of a single Entity.

Therefore, the relationship is not necessarily:

```text
one Entity = one State
```

Instead:

```text
                  ┌── State A
                  │
Entity ───────────┼── State B
                  │
                  └── State C
```

and a State may also describe relationships or collections involving multiple Entities.

This allows the computational decomposition to follow the semantics of the modeled system rather than its object hierarchy.

---

## 7. Artifacts

A State becomes a **Reed Artifact** when it participates in the computational dependency graph.

Therefore:

```text
State
  │
  │ exposed to Reed
  ▼
Artifact
```

Not every domain value necessarily needs to become an independent Artifact.

Artifact boundaries should represent meaningful computational dependencies.

For example:

```text
State A ──┐
          │
State B ──┼──► Model ──► State D
          │
State C ──┘
```

maps to Reed as:

```text
Artifact A ──┐
             │
Artifact B ──┼──► Node ──► Artifact D
             │
Artifact C ──┘
```

The distinction is important:

> **State is a modeling concept. Artifact is a computational representation of State.**

---

## 8. Nodes

A Loom Model is implemented computationally through a Reed Node.

```text
Model
  │
  │ implemented by
  ▼
Node
```

The Node declares the dependencies required by the Model and produces the Artifact representing its output State.

Conceptually:

```text
State A ──┐
          │
State B ──┼──► Model
          │
State C ──┘
```

becomes:

```text
Artifact A ──┐
             │
Artifact B ──┼──► Node ──► Artifact D
             │
Artifact C ──┘
```

The Node is therefore the **computational realization of a Model**, not the Entity being modeled.

---

## 9. Explicit Dependencies

Information affecting a Model should preferably appear as an explicit dependency rather than hidden mutable state.

Suppose a Model depends on:

```text
Current State
Reference
Environment
Constraint
```

The preferred representation is:

```text
Current State ────┐
Reference ─────────┤
Environment ───────┼──► Model ──► New State
Constraint ────────┘
```

rather than embedding every dependency into:

```text
EntityState
├── own state
├── references
├── environment
├── constraints
├── other entities
└── ...
```

This preserves dependency visibility and makes the computational structure explicit to Reed.

It also improves provenance, observability, invalidation, and reasoning about propagation.

---

## 10. Collections

A simulation commonly contains multiple instances of the same State type.

Conceptually:

```text
State<A>
State<B>
State<C>
```

Reed currently associates an Artifact type with a unique producer Node.

Until Reed provides instance-level Artifact semantics, Loom represents these cases using **collection Artifacts** when appropriate.

For example:

```text
AircraftStates
│
├── AircraftState<A>
├── AircraftState<B>
└── AircraftState<C>
```

Conceptually:

```python
Collection[AircraftState]
```

The important distinction is:

```text
AircraftState
    ↓
domain State of one aircraft

AircraftStates
    ↓
computational Artifact containing
multiple AircraftState values
```

Therefore, collection boundaries are primarily a computational concern and should not erase the identity of individual domain States.

---

## 11. Model Granularity

Not every mathematical transformation needs to become an independent Model or Reed Node.

For example:

```text
Model
│
├── operation A
├── operation B
├── equation C
└── calculation D
```

may legitimately remain one Model.

A transformation should become an independent Model when the separation has meaningful modeling or computational value, such as:

- independent dependencies;
- independent outputs;
- independent lifecycle;
- independent recomputation;
- meaningful reuse;
- meaningful observability;
- potential independent execution.

This prevents the computational graph from becoming a direct transcription of every function or equation in the implementation.

---

## 12. Model Composition

Complex Models may be composed from smaller Models.

Externally:

```text
Input State
     │
     ▼
Complex Model
     │
     ▼
Output State
```

Internally:

```text
Input
  │
  ▼
Model A
  │
  ▼
Intermediate State
  │
  ▼
Model B
  │
  ▼
Intermediate State
  │
  ▼
Model C
  │
  ▼
Output
```

When these internal transformations require explicit computational dependencies, they may be represented through a Reed Flow.

Therefore:

```text
Complex Model
      │
      ▼
Composite Flow
├── Node A
├── Node B
└── Node C
```

Composition allows Loom to represent systems at different levels of abstraction without changing the fundamental State/Model semantics.

---

## 13. Derived State

Some States are derived entirely from other States.

For example:

```text
State A ──┐
          ├──► Model ──► Derived State
State B ──┘
```

Derived State should remain explicit when it represents meaningful information used elsewhere in the model.

This is preferable to repeatedly computing the same implicit quantity inside unrelated Models.

However, trivial intermediate calculations do not necessarily require independent State or Artifact representations.

The boundary should reflect modeling significance and computational utility.

---

## 14. State Transition and Time

Dynamic simulation requires repeated state transformations:

```text
State(t)
   │
   ▼
 Model
   │
   ▼
State(t + Δt)
   │
   ▼
 Model
   │
   ▼
State(t + 2Δt)
```

This introduces temporal recurrence that is conceptually different from the structural dependency graph between Models.

The structural graph describes:

> **what depends on what**

while temporal progression describes:

> **how the system evolves from one simulation instant to another**

These concerns should remain separate.

The detailed semantics of simulation time, snapshots, previous state, and temporal propagation are defined in:

[`time.md`](time.md)

---

## 15. Modeling Decision Rule

When introducing a concept into Loom, classify it before implementing it:

```text
Does it represent something in the domain?
                │
               yes
                ▼
             Entity


Does it describe information about the system?
                │
               yes
                ▼
              State
                │
                │ participates in computation?
                ▼
             Artifact


Does it transform or produce State?
                │
               yes
                ▼
              Model
                │
                │ represented computationally?
                ▼
               Node
```

This classification should happen before deciding which Python class, Reed primitive, or Flow should implement the concept.

---

## 16. Core Invariants

The State/Model architecture follows these invariants:

1. **Entities represent domain concepts.**
2. **States represent information about the modeled system.**
3. **States contain data, not the behavior responsible for transforming themselves.**
4. **Models produce or transform State.**
5. **Models should not own persistent domain state.**
6. **A State becomes an Artifact when exposed as a computational dependency through Reed.**
7. **A Model maps to a Node when represented in the Reed computational graph.**
8. **A Node represents computation, not the Entity being modeled.**
9. **Dependencies affecting a Model should be explicit whenever they are computationally meaningful.**
10. **Not every State requires an independent Artifact.**
11. **Not every transformation requires an independent Node.**
12. **Collections may represent multiple instances of the same domain State under Reed's current producer semantics.**
13. **Complex Models may be composed from smaller Models through Flows.**
14. **Structural dependencies and temporal recurrence are separate concerns.**
15. **The architecture should grow by introducing explicit States and Models rather than accumulating responsibilities inside existing domain objects.**