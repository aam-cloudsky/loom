"""Deferred corridor and fleet layer. **Not part of the V1 flight dynamics.**

Every module here models an object named in the research proposal's taxonomy
(section 4.1: the package, the particle, the lane, the corridor, the
droneport) that ``FlightDynamicsFlow`` explicitly does not own: mission
planning, routing, scheduling and fleet assignment.

It is quarantined rather than deleted because ``not_to_do.md`` permits
deleting legacy code only once its responsibility has been migrated,
intentionally superseded or classified as obsolete. This code is *deferred*,
which is none of those: it is correct modeling that V1 simply does not reach.

``legacy.aircraft.Aircraft`` is the pre-V1 mutable god-object, superseded by
the ``Aircraft``/``AircraftState`` split in ``loom.models``. It is retained
here only so that ``Lane``, ``Droneport`` and ``Mission`` remain runnable.
**No V1 module may import it.**

Invariants, enforced by ``tests/test_package_boundary.py``:

* nothing in this package imports any ``loom`` module outside this package;
* nothing outside this package imports it, with one transitional exception --
  ``nodes/flight_dynamics/kinematics/kinematics.py``, which still operates on
  the god-object and is decomposed by Slices 4 and 5.

This package is closed: no slice of the flight-dynamics plan adds to it.
"""
