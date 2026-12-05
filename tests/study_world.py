"""World of the crossing study for tests: the default aircraft on one lane."""

import loom

A_MAX = 5.6618720173484425


def world(
    length: float = 5000.0, width: float = 10.0, reserve: float = 0.2
) -> loom.WorldConfig:
    data = {
        "world": {
            "simulation": {
                "decision_dt": "1/15",
                "physics_dt": "1/240",
                "check_invariants": False,
                "detect_overlaps": True,
            },
            "aircraft": {
                "radius": 2.08,
                "v_max": 20.0,
                "a_max": A_MAX,
                "b_max": A_MAX,
                "j_max": 20.0,
                "t_react": 1.0,
                "pilot": "compliant",
            },
            "corridors": {
                "main": {
                    "origin": [0.0, 0.0, 0.0],
                    "destination": [length, 0.0, 0.0],
                    "lanes": [
                        {"width": width, "min_speed": 5.0, "capacity_reserved": reserve}
                    ],
                }
            },
        }
    }
    return loom.config.from_mapping(data).world
