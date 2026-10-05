"""Spatial aircraft neighborhood."""

import numpy as np
from scipy.spatial import cKDTree  # type: ignore

from loom.models.aircraft import Aircraft


class Neighborhood:
    """Spatial index of aircraft positions."""

    def __init__(self, aircrafts: list[Aircraft]) -> None:
        self.aircrafts = aircrafts

        # cKDTree cannot be built from an empty point set.
        self._tree = (
            cKDTree(
                np.asarray([
                    aircraft.position
                    for aircraft in aircrafts
                ])
            )
            if aircrafts
            else None
        )

        self._max_radius = max(
            (aircraft.radius for aircraft in aircrafts),
            default=0.0,
        )

    def nearby(
        self,
        distance: float,
        aircraft: Aircraft,
    ) -> list[Aircraft]:
        """Return aircraft within a surface-to-surface distance."""

        if self._tree is None:
            return []

        query_radius = (
            distance
            + aircraft.radius
            + self._max_radius
        )

        indices = self._tree.query_ball_point(
            aircraft.position,
            query_radius,
        )

        return [
            neighbor
            for index in indices
            if (neighbor := self.aircrafts[int(index)]) is not aircraft
            and self._clearance(aircraft, neighbor) <= distance
        ]

    @staticmethod
    def _clearance(
        aircraft: Aircraft,
        neighbor: Aircraft,
    ) -> float:
        """Return the surface-to-surface distance between two aircraft."""

        return float(
            np.linalg.norm(
                aircraft.position
                - neighbor.position
            )
            - aircraft.radius
            - neighbor.radius
        )
