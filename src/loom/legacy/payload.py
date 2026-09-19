from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Payload:
    id: str
    weight: float

    origin: str
    destination: str

    current_droneport_id: str | None = None
    current_mission_id: str | None = None
    mission_history: list[str] = field(default_factory=list)
