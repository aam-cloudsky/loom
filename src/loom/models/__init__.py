"""Shared domain artifacts, reusable across any Loom flow.

`AircraftId`, `Aircraft` and `AircraftState` are exchanged across flow
boundaries and represent durable Loom state (per
docs/flight_dynamics_docs/flight_dynamics_implementation_plan.md, package
organization rule: "If a type is a domain artifact exchanged across flows or
represents durable Loom state, prefer a shared domain/model package.").

This package must never import anything else from `loom` (see
tests/test_package_boundary.py::test_models_has_no_loom_dependencies): it is
the root of the dependency graph.
"""

from loom.models.aircraft import Aircraft, AircraftId, AircraftState, AircraftStates

__all__ = ["Aircraft", "AircraftId", "AircraftState", "AircraftStates"]
