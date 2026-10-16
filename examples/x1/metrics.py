"""X1 acceptance metrics (docs/architecture.md section 12.1).

Pure functions over recorded series. The criteria and tolerances were fixed
before the experiment and must not be changed after seeing results.

Series are sampled after every physics step while the mission is active:
``t`` (s), aircraft ``p``, ``v``, ``a`` and reference ``pr``, ``vr``
(arrays of shape (N, 3)).
"""

from dataclasses import asdict, dataclass

import numpy as np

RELATIVE_TOLERANCE = 1e-9  # physical limits
ABSOLUTE_TOLERANCE = 1e-12
CRUISE_SPEED_TOLERANCE = 1e-9  # m/s, "reference holds constant speed"
CRUISE_HOLD = 10.0  # s, the cruise window starts after this hold time

# Tolerances fixed before the experiment (section 12.1).
MAX_TRACKING_ERROR = 2.08  # m, the aircraft radius
CRUISE_RMS_POSITION = 0.10  # m
CRUISE_RMS_VELOCITY = 0.05  # m/s
MAX_OVERSHOOT_RATIO = 0.10
COMPLETION_MARGIN = 10.0  # s after the reference reaches the destination


@dataclass(frozen=True)
class Thresholds:
    """Acceptance thresholds; defaults are the values fixed in section 12.1."""

    max_tracking_error: float = MAX_TRACKING_ERROR
    cruise_rms_position: float = CRUISE_RMS_POSITION
    cruise_rms_velocity: float = CRUISE_RMS_VELOCITY
    max_overshoot_ratio: float = MAX_OVERSHOOT_RATIO
    completion_margin: float = COMPLETION_MARGIN
    cruise_hold: float = CRUISE_HOLD


@dataclass
class Criterion:
    name: str
    value: float | None
    threshold: str
    passed: bool | None  # None: not evaluable


@dataclass
class Series:
    t: np.ndarray
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    pr: np.ndarray
    vr: np.ndarray


def tracking_errors(s: Series) -> tuple[np.ndarray, np.ndarray]:
    """Return e_p(t) = |p_a - p_r| and e_v(t) = |v_a - v_r|."""

    return np.linalg.norm(s.p - s.pr, axis=1), np.linalg.norm(s.v - s.vr, axis=1)


def cruise_window(
    t: np.ndarray, reference_speed: np.ndarray, cruise: float, hold: float = CRUISE_HOLD
) -> tuple[int, int] | None:
    """Return [start, end) indices of the cruise window, or None.

    The window covers the longest run where the reference speed equals the
    cruise speed (within tolerance), starting ``CRUISE_HOLD`` s after the run
    begins.
    """

    at_cruise = np.abs(reference_speed - cruise) <= CRUISE_SPEED_TOLERANCE
    best: tuple[int, int] | None = None
    start = None
    for index, flag in enumerate([*at_cruise, False]):
        if flag and start is None:
            start = index
        elif not flag and start is not None:
            if best is None or index - start > best[1] - best[0]:
                best = (start, index)
            start = None
    if best is None:
        return None
    first = int(np.searchsorted(t, t[best[0]] + hold))
    return (first, best[1]) if first < best[1] - 1 else None


def overshoot_ratio(longitudinal_error: np.ndarray) -> tuple[float, float]:
    """Return (overshoot / largest excursion, largest excursion).

    The largest excursion is max |e_long|. The overshoot is the largest
    excursion of e_long on the opposite side, after that peak.
    """

    peak = int(np.argmax(np.abs(longitudinal_error)))
    largest = float(abs(longitudinal_error[peak]))
    if largest == 0.0:
        return 0.0, 0.0
    sign = np.sign(longitudinal_error[peak])
    after = -sign * longitudinal_error[peak:]
    overshoot = float(max(0.0, after.max()))
    return overshoot / largest, largest


def evaluate(
    s: Series,
    *,
    dt: float,
    v_max: float,
    a_max: float,
    j_max: float,
    direction: np.ndarray,
    cruise_speed: float,
    reference_arrival_time: float | None,
    completion_time: float | None,
    thresholds: Thresholds | None = None,
) -> dict[str, object]:
    """Evaluate every X1 criterion and return a JSON-ready dictionary."""

    th = Thresholds() if thresholds is None else thresholds
    e_p, e_v = tracking_errors(s)
    speed = np.linalg.norm(s.v, axis=1)
    accel = np.linalg.norm(s.a, axis=1)
    jolt = np.linalg.norm(np.diff(np.vstack([np.zeros(3), s.a]), axis=0), axis=1)

    worst_speed = float((speed / v_max).max())
    worst_accel = float((accel / a_max).max())
    worst_jolt = float((jolt / (j_max * dt)).max())
    limits_ok = (
        worst_speed <= 1 + RELATIVE_TOLERANCE
        and bool(np.all(accel <= a_max * (1 + RELATIVE_TOLERANCE) + ABSOLUTE_TOLERANCE))
        and bool(
            np.all(jolt <= j_max * dt * (1 + RELATIVE_TOLERANCE) + ABSOLUTE_TOLERANCE)
        )
    )

    reference_speed = np.linalg.norm(s.vr, axis=1)
    window = cruise_window(s.t, reference_speed, cruise_speed, th.cruise_hold)
    if window is None:
        rms_p = rms_v = None
        converging: bool | None = None
        e_start = e_end = None
    else:
        i, j = window
        rms_p = float(np.sqrt(np.mean(e_p[i:j] ** 2)))
        rms_v = float(np.sqrt(np.mean(e_v[i:j] ** 2)))
        e_start, e_end = float(e_p[i]), float(e_p[j - 1])
        converging = e_end <= e_start

    e_long = (s.p - s.pr) @ direction
    ratio, largest = overshoot_ratio(e_long)

    # T_ref is the time the reference reaches the destination. If the aircraft
    # arrives first, the mission completes (and its reference is removed)
    # before T_ref exists: completion then happened before T_ref, so the
    # criterion "completion <= T_ref + 10 s" holds.
    deadline = (
        None
        if reference_arrival_time is None
        else reference_arrival_time + th.completion_margin
    )
    if completion_time is None:
        completed_in_time: bool | None = False
    elif deadline is None:
        completed_in_time = True
    else:
        completed_in_time = completion_time <= deadline

    settle = settling_time(s.t, e_p)

    criteria = [
        Criterion(
            "physical limits every step",
            max(worst_speed, worst_accel, worst_jolt),
            "max of |v|/v_max, |a|/a_max, |da|/(j_max dt) <= 1 (+1e-9)",
            limits_ok,
        ),
        Criterion(
            "max e_p (m)",
            float(e_p.max()),
            f"<= {th.max_tracking_error}",
            bool(e_p.max() <= th.max_tracking_error),
        ),
        Criterion(
            "cruise RMS e_p (m)",
            rms_p,
            f"<= {th.cruise_rms_position}",
            None if rms_p is None else rms_p <= th.cruise_rms_position,
        ),
        Criterion(
            "cruise RMS e_v (m/s)",
            rms_v,
            f"<= {th.cruise_rms_velocity}",
            None if rms_v is None else rms_v <= th.cruise_rms_velocity,
        ),
        Criterion(
            "cruise convergence e_p(end) - e_p(start) (m)",
            None if e_start is None else e_end - e_start,
            "<= 0",
            converging,
        ),  # type: ignore[operator]
        Criterion(
            "longitudinal overshoot ratio",
            ratio,
            f"<= {th.max_overshoot_ratio}",
            ratio <= th.max_overshoot_ratio,
        ),
        Criterion(
            "mission completion time (s)",
            completion_time,
            f"<= T_ref + {th.completion_margin:g} s"
            + (
                " (aircraft arrived before its reference)"
                if deadline is None
                else f" = {deadline:.3f} s"
            ),
            completed_in_time,
        ),
    ]

    return {
        "criteria": [asdict(c) for c in criteria],
        "passed": all(c.passed is True for c in criteria),
        "reported": {
            "samples": len(s.t),
            "duration_s": float(s.t[-1]),
            "reference_arrival_time_s": reference_arrival_time,
            "completion_time_s": completion_time,
            "cruise_window_s": None
            if window is None
            else [float(s.t[window[0]]), float(s.t[window[1] - 1])],
            "max_e_v_mps": float(e_v.max()),
            "largest_longitudinal_excursion_m": largest,
            "settling_time_s": settle,
            "worst_ratio_speed": worst_speed,
            "worst_ratio_accel": worst_accel,
            "worst_ratio_jolt": worst_jolt,
        },
    }


def settling_time(
    t: np.ndarray, e_p: np.ndarray, fraction: float = 0.1
) -> float | None:
    """First time after which e_p stays below ``fraction`` of its maximum."""

    threshold = fraction * float(e_p.max())
    above = np.nonzero(e_p > threshold)[0]
    if len(above) == 0:
        return float(t[0])
    last = int(above[-1])
    return None if last + 1 >= len(t) else float(t[last + 1])
