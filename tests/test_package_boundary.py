"""Package boundary checks introduced by Slice 1.

These tests encode the dependency direction fixed by
``docs/implementation/slice-01-architect-results.md``::

    models/  <──  nodes/flight_dynamics/          legacy/   (isolated)

They work by parsing each module's AST rather than by importing it, for two
reasons. A violation is then reported as a named edge -- "module X imports
module Y" -- instead of as an import error whose cause has to be inferred, and
the four modules that cannot yet be imported at all are still checked.
"""

from __future__ import annotations

import ast
import importlib
import pathlib

import pytest

import loom

SRC = pathlib.Path(loom.__file__).parent

# Slice 1 recorded one transitional exception here (kinematics.py depending
# on loom.legacy.aircraft.Aircraft, because propagate() had not been
# decomposed yet). Slice 5 removed it: kinematics.py now imports only
# loom.models. No V1 module may depend on loom.legacy any more.


def _modules() -> dict[str, pathlib.Path]:
    """Every module in the distribution, keyed by dotted name."""
    modules = {}
    for path in sorted(SRC.rglob("*.py")):
        relative = path.relative_to(SRC.parent).with_suffix("")
        parts = list(relative.parts)
        if parts[-1] == "__init__":
            parts.pop()
        modules[".".join(parts)] = path
    return modules


def _loom_imports(path: pathlib.Path) -> set[str]:
    """Dotted `loom.*` module names imported by one file, guarded or not."""
    found: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.ImportFrom):
            if node.level == 0 and node.module and node.module.startswith("loom"):
                found.add(node.module)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name.startswith("loom"):
                    found.add(alias.name)
    return found


def test_legacy_is_self_contained() -> None:
    """`loom.legacy` must not import any `loom` module outside itself.

    The quarantined corridor and fleet layer has to stay runnable on its own;
    a dependency on V1 would make retiring it a breaking change.
    """
    offenders = {
        name: sorted(
            imported
            for imported in _loom_imports(path)
            if not imported.startswith("loom.legacy")
        )
        for name, path in _modules().items()
        if name.startswith("loom.legacy")
    }
    assert {name: edges for name, edges in offenders.items() if edges} == {}


def test_no_v1_module_depends_on_legacy() -> None:
    """No module outside `loom.legacy` may import it.

    Slice 1 recorded one transitional exception (kinematics.py); Slice 5
    removed it by decomposing `propagate()`. This test now enforces the
    dependency direction with no exception at all.
    """
    dependents = sorted(
        name
        for name, path in _modules().items()
        if not name.startswith("loom.legacy")
        and any(i.startswith("loom.legacy") for i in _loom_imports(path))
    )
    assert dependents == []


def test_models_has_no_loom_dependencies() -> None:
    """`loom.models` is the root of the dependency graph.

    It may import within itself (e.g. `aircraft.py` importing `geometry.py`)
    but nothing outside `loom.models`.
    """
    offenders = {
        name: sorted(
            imported
            for imported in _loom_imports(path)
            if not imported.startswith("loom.models")
        )
        for name, path in _modules().items()
        if name.startswith("loom.models")
    }
    assert {name: edges for name, edges in offenders.items() if edges} == {}


@pytest.mark.parametrize(
    "module_name",
    [
        "loom.states",
        "loom.states.aircraft",
        "loom.nodes.aircraft_dynamics",
        "loom.nodes.dynamics_preparation",
    ],
)
def test_removed_modules_are_gone(module_name: str) -> None:
    """Slice 1 removed these; nothing may resurrect them by accident.

    `loom.states` was emptied by the quarantine and the two node modules were
    classified obsolete because `dynamics_preparation` has no body, so the
    pair could never execute.
    """
    with pytest.raises(ModuleNotFoundError):
        importlib.import_module(module_name)
