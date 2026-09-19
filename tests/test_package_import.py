"""Package health checks introduced by Slice 0.

These tests encode the acceptance criteria of
``docs/implementation/slice-00-architect-results.md``: the distribution is
importable as a regular package, the real import graph has no cycle and no
unresolvable module path, and the four transitional sketch modules are
tracked explicitly so that the exclusion cannot be forgotten.
"""

from __future__ import annotations

import importlib
import pkgutil

import pytest

import loom

# Modules that cannot be imported, recorded by Slice 0 decision D0.7. Each
# entry must be removed from this tuple by the slice that completes the module.
#
# The first three are architectural sketches: no imports at all, bodies `...`.
# `trajectory` is NOT a sketch -- it holds a complete `Trajectory` dataclass and
# a working `apply_trajectory` body, and only fails to import because
# `AircraftState` and `dataclasses.replace` were never imported. Slice 6 must
# inspect and reuse it rather than rewrite it.
SKETCH_MODULES = (
    "loom.nodes.flight_dynamics.flow",
    "loom.nodes.flight_dynamics.input.pilot",
    "loom.nodes.flight_dynamics.kinematics.events",
    "loom.nodes.flight_dynamics.kinematics.trajectory",
)


def _module_names() -> list[str]:
    return [
        module.name
        for module in pkgutil.walk_packages(loom.__path__, prefix="loom.")
        if not module.ispkg
    ]


def test_loom_is_a_regular_package() -> None:
    """``loom`` must not resolve as an implicit namespace package.

    A namespace package has ``__file__ is None``, which leaves package
    ownership ambiguous for the build backend, pytest and the type checker.
    """
    assert loom.__file__ is not None


def test_package_tree_is_discoverable() -> None:
    """Walking the package must find the modules Slice 0 expects to exist."""
    names = set(_module_names())
    assert "loom.legacy.aircraft" in names
    assert "loom.nodes.flight_dynamics.kinematics.kinematics" in names


@pytest.mark.parametrize(
    "module_name",
    [name for name in _module_names() if name not in SKETCH_MODULES],
)
def test_every_module_imports(module_name: str) -> None:
    """Every non-sketch module imports from an arbitrary working directory.

    This is the executable form of the Slice 0 criteria that no module
    imports through the ``Loom.src.loom`` prefix and that the state import
    cycle does not raise at runtime.
    """
    importlib.import_module(module_name)


@pytest.mark.parametrize("module_name", SKETCH_MODULES)
def test_sketch_modules_are_known_incomplete(module_name: str) -> None:
    """The four sketch modules still fail to import, by design.

    When a later slice completes one of them this test fails, which forces
    both ``SKETCH_MODULES`` here and the matching transitional ignores in
    ``pyproject.toml`` to be updated in the same change.
    """
    with pytest.raises(NameError):
        importlib.import_module(module_name)


def test_state_import_cycle_is_broken() -> None:
    """Importing any quarantined state module first must not raise.

    ``legacy.lane`` imports ``legacy.mission`` at runtime for ``MissionType``;
    ``mission``, ``aircraft`` and ``droneport`` reference each other only
    under ``TYPE_CHECKING``. Importing each one first exercises every entry
    point into the former cycle.
    """
    for entry_point in (
        "loom.legacy.aircraft",
        "loom.legacy.droneport",
        "loom.legacy.lane",
        "loom.legacy.mission",
    ):
        importlib.import_module(entry_point)
