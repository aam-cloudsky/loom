class FlightEvent(Protocol):
    ...


@dataclass(frozen=True)
class CollisionEvent:
    aircraft_ids: tuple[str, str]
    time_offset: float


def detect_events(
    trajectories: tuple[Trajectory, ...],
    delta_t: float,
) -> tuple[FlightEvent, ...]:
    ...
