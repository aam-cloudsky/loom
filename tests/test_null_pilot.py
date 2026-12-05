"""NullPilot: zero command; an aircraft keeps the velocity it was activated with."""

import numpy as np

from helpers import aircraft, simulation, vec
from loom import (
    Neighborhood,
    NullPilot,
    Position,
    ReferenceParticle,
    Velocity,
    activate,
    run,
)


def test_command_is_zero_with_or_without_reference_and_neighbors() -> None:
    plane = aircraft("p", vec(10.0), vec(3.0))
    other = aircraft("o", vec(12.0), vec(-3.0))
    reference = ReferenceParticle(
        position=Position(vec(50.0)),
        velocity=Velocity(vec(10.0)),
        v_max=20.0,
        a_max=5.0,
        b_max=5.0,
        t_react=1.0,
        radius=2.08,
    )
    pilot = NullPilot()
    for ref in (None, reference):
        for neighborhood in (Neighborhood([plane]), Neighborhood([plane, other])):
            command = pilot(plane, ref, neighborhood)
            assert np.array_equal(command, np.zeros(3))


def test_aircraft_activated_with_a_velocity_keeps_it() -> None:
    sim = simulation()
    crossing_velocity = vec(0.0, 5.0)
    intruder = aircraft("intruder", pilot=NullPilot())
    activate(
        sim.registry, intruder, Position(vec(100.0, -75.0)), Velocity(crossing_velocity)
    )
    run(sim, 30.0)
    assert np.allclose(intruder.velocity, crossing_velocity, rtol=0, atol=1e-12)
    assert np.allclose(intruder.position, vec(100.0, 75.0), rtol=0, atol=1e-9)


def test_aircraft_activated_at_rest_hovers() -> None:
    sim = simulation()
    obstacle = aircraft("obstacle", pilot=NullPilot())
    activate(sim.registry, obstacle, Position(vec(300.0)), Velocity(vec(0.0)))
    run(sim, 10.0)
    assert np.array_equal(obstacle.position, vec(300.0))
    assert np.array_equal(obstacle.velocity, vec(0.0))
