class Pilot(Protocol):
    def act(
        self,
        observation: Observation,
        delta_t: float,
    ) -> "ControlCommand":
        ...


@dataclass(frozen=True)
class ControlCommand:
    acceleration: np.ndarray


class CarFollowingPilot:
    def act(
        self,
        observation: Observation,
        delta_t: float,
    ) -> ControlCommand:
        ...
