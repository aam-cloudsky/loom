from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from loom.states.aircraft import Aircraft


@dataclass
class Droneport:
    id: str
    position: np.ndarray
    fleet: [Aircraft] = field(default_factory=list)
