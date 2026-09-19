# Loom Architecture

## Core abstraction

Loom represents dynamic systems through three fundamental concepts:

- **Entity** — something that exists in the modeled domain.
- **State** — information describing the system at a simulation instant.
- **Model** — a transformation that produces state.

## Mapping to Reed

| Loom | Reed |
|---|---|
| State | Artifact |
| Model | Node |
| Model composition | Flow |

## Architectural principles

...

## Collections

...

## Temporal evolution

Loom models temporal evolution as state transitions:

State(t) → Model → State(t + Δt)

The detailed temporal semantics are described in
[Time and State Evolution](concepts/time.md).

## Domain modeling

The application of these principles to aircraft is described in
[Aircraft Modeling](concepts/aircraft.md).

## Architectural invariants

...