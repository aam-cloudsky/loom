"""State-transition artifacts used by the Flight Dynamics flow."""

from __future__ import annotations

from dataclasses import dataclass

from loom.models.aircraft import AircraftStates


@dataclass(frozen=True)
class NextAircraftStates(AircraftStates):
    """`AircraftStates(t + delta_t)`: a distinct type from `AircraftStates`.

    A trivial subclass adding no fields: it inherits `AircraftStates`'
    `by_id`/`__iter__`/`__len__` unchanged. The distinct runtime type is
    required by Reed's self-flow check
    (`reed.composition.node.domain_signature.DomainNodeSignatureParser.
    _validate_self_flow`): Final State's flow-level function consumes
    `AircraftStates` (the common X_t snapshot shared with Perception) while
    producing the next snapshot, so producing `AircraftStates` itself would
    be rejected as a self-flow.
    """
