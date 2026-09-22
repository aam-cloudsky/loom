"""Pilot interface.

A Pilot represents the decision-making policy responsible for converting
an aircraft observation into a control command.

Pilots are independent of the simulation execution mechanism. They do not
interact with Reed, access the global simulation state, or propagate
aircraft dynamics.
"""

from __future__ import annotations

from typing import Protocol

from loom.nodes.flight_dynamics.artifacts.control import ControlCommand
from loom.nodes.flight_dynamics.artifacts.observation import Observation


class Pilot(Protocol):
    """Decision-making policy for an aircraft."""

    def act(
        self,
        observation: Observation,
        delta_t: float,
    ) -> ControlCommand:
        """Produce a control command from the current observation."""
        ...
