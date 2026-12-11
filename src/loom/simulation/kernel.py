"""Physics phase in Rust (item SP, D-31).

``SimulationConfig(engine="rust")`` runs the physics substeps of a decision
interval in the extension ``loom_kernel`` (``rust/loom_kernel``). This module
gathers the active aircraft, the lanes and their in-transit references into
arrays, calls the kernel once per interval (once per substep when an observer
watches every physics step), and writes the new state and the events back
into the objects. The Python engine stays the reference: both run the same
equations (``tests/test_engine_parity.py``).
"""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.quantities import Acceleration, Position, Velocity
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.reference_motion.lane_dynamics import BALLISTIC, Intrusion
from loom.simulation.obstacles import all_formation_members

if TYPE_CHECKING:
    from loom.simulation.simulation import Simulation

try:
    import loom_kernel  # type: ignore[import-not-found, import-untyped, unused-ignore]
except ImportError:  # pragma: no cover - depends on the build
    loom_kernel = None


def available() -> bool:
    """Return whether the Rust extension is installed."""

    return loom_kernel is not None


def _vectors(values: list[np.ndarray]) -> np.ndarray:
    return np.array(values, dtype=float).reshape(-1, 3)


def step(
    simulation: Simulation, on_physics_step: Callable[[Simulation], None] | None
) -> None:
    """The physics phase of ``Simulation.step``, run by the Rust kernel."""

    if loom_kernel is None:
        raise RuntimeError(
            "engine='rust' needs the extension loom_kernel: "
            "uv pip install ./rust/loom_kernel"
        )
    if on_physics_step is None:
        _interval(simulation, simulation.config.substeps)
        return
    for _ in range(simulation.config.substeps):
        _interval(simulation, 1)
        on_physics_step(simulation)


def _interval(sim: Simulation, substeps: int) -> None:
    dt = sim.config.physics_dt
    active = sim.registry.active()
    rows = {aircraft.id: k for k, aircraft in enumerate(active)}
    for aircraft in active:
        if aircraft.command is None:
            raise RuntimeError(f"No held command for active aircraft {aircraft.id!r}")

    ac_pos = _vectors([a.position for a in active])
    ac_vel = _vectors([a.velocity for a in active])
    ac_acc = _vectors([a.acceleration for a in active])
    ac_cmd = _vectors([a.command for a in active])  # type: ignore[misc]
    ac_par = np.array(
        [[a.radius, a.v_max, a.a_max, a.j_max] for a in active], dtype=float
    ).reshape(-1, 4)
    ac_active = np.ones(len(active), dtype=bool)
    ac_doomed = np.array([a.id in sim._doomed for a in active], dtype=bool)
    ac_arrival = np.zeros((len(active), 11))
    for k, aircraft in enumerate(active):
        mission = sim.missions.get(aircraft.id)
        if mission is not None:
            c = mission.corridor
            ac_arrival[k] = [1.0, *c.origin, *c.direction, c.length, *c.destination]

    lanes = [lane for corridor in sim.corridors for lane in corridor.lanes]
    owners = {id(m.reference): aircraft_id for aircraft_id, m in sim.missions.items()}
    members = all_formation_members(lanes, owners)
    lane_par = np.array(
        [
            [
                *lane.origin,
                *lane.direction,
                *lane.destiny,
                lane.length,
                lane.width,
                lane.min_speed,
                lane.operating_speed,
            ]
            for lane in lanes
        ],
        dtype=float,
    ).reshape(-1, 13)
    references: list[ReferenceParticle] = []
    lane_refs = [0]
    member_ids: list[int] = []
    lane_members = [0]
    for lane in lanes:
        references += lane.formation.in_transit
        lane_refs.append(len(references))
        member_ids += [rows[i] for i in members[id(lane)] if i in rows]
        lane_members.append(len(member_ids))
    ref_pos = _vectors([r.position for r in references])
    ref_vel = _vectors([r.velocity for r in references])
    ref_par = np.array(
        [[r.v_max, r.a_max, r.b_max, r.t_react, r.radius] for r in references],
        dtype=float,
    ).reshape(-1, 5)
    touching = np.array(
        [(rows[a], rows[b]) for a, b in sim._touching if a in rows and b in rows],
        dtype=np.int64,
    ).reshape(-1, 2)

    out = loom_kernel.advance_interval(
        substeps,
        dt,
        sim.config.reference_update == BALLISTIC,
        sim.config.landing,
        ac_pos,
        ac_vel,
        ac_acc,
        ac_cmd,
        ac_par,
        ac_active,
        ac_doomed,
        ac_arrival,
        lane_par,
        np.array(lane_refs, dtype=np.int64),
        np.arange(len(references), dtype=np.int64),
        np.array(lane_members, dtype=np.int64),
        np.array(member_ids, dtype=np.int64),
        ref_pos,
        ref_vel,
        ref_par,
        touching,
        sim.config.detect_overlaps,
    )

    for k, aircraft in enumerate(active):
        aircraft.position = Position(ac_pos[k].copy())
        aircraft.velocity = Velocity(ac_vel[k].copy())
        aircraft.acceleration = Acceleration(ac_acc[k].copy())
    for k, reference in enumerate(references):
        reference.position = Position(ref_pos[k].copy())
        reference.velocity = Velocity(ref_vel[k].copy())
    for lane, order in zip(lanes, out["lanes"], strict=True):
        lane.formation.in_transit[:] = [references[k] for k in order]
    for k, lane_index in out["arrived"]:
        lanes[lane_index].formation.at_destination.append(references[k])

    for _, k in out["landed"]:
        sim.registry.active_ids.discard(active[k].id)
        sim._landed.add(active[k].id)

    onsets: dict[int, list[tuple[str, str, float]]] = {}
    for s, i, j, clearance in out["onsets"]:
        a, b = active[i].id, active[j].id
        onsets.setdefault(s, []).append((min(a, b), max(a, b), clearance))
    overlaps: dict[int, list[tuple[str, str, float]]] = {}
    for s, i, j, clearance in out["overlaps"]:
        a, b = active[i].id, active[j].id
        overlaps.setdefault(s, []).append((min(a, b), max(a, b), clearance))
    intrusions: dict[int, list[Intrusion]] = {}
    for s, r, is_aircraft, k, gap, floor in out["intrusions"]:
        leader: ReferenceParticle | Aircraft = (
            active[k] if is_aircraft else references[k]
        )
        intrusions.setdefault(s, []).append(
            Intrusion(references[r], leader, gap, floor)
        )

    from loom.simulation.simulation import Collision, Overlap

    for s in range(substeps):
        time = (sim.physics_steps + 1) * dt
        for first, second, clearance in sorted(overlaps.get(s, [])):
            sim.overlaps.append(Overlap(time, first, second, clearance))
        for first, second, clearance in sorted(onsets.get(s, [])):
            sim.collisions.append(Collision(time, first, second, clearance))
            sim._doomed.update((first, second))
        sim.physics_steps += 1
        sim._record_intrusions(intrusions.get(s, []), owners)
    sim._touching = {
        (min(active[i].id, active[j].id), max(active[i].id, active[j].id))
        for i, j in out["touching"]
    }

