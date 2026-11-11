"""Layer rule: the core never imports loom.experiments, and holds no randomness."""

import ast
from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "src" / "loom"
EXPERIMENTS = CORE / "experiments"
RANDOM_NAMES = {"random", "default_rng", "SeedSequence", "Generator", "PCG64"}


def core_modules() -> list[Path]:
    return [p for p in CORE.rglob("*.py") if EXPERIMENTS not in p.parents]


def imported_modules(path: Path) -> set[str]:
    names: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
    return names


def test_core_does_not_import_experiments() -> None:
    offenders = [
        str(p.relative_to(CORE))
        for p in core_modules()
        if any(m.startswith("loom.experiments") for m in imported_modules(p))
    ]
    assert offenders == []


def test_core_holds_no_randomness() -> None:
    offenders = []
    for path in core_modules():
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            name = (
                node.attr
                if isinstance(node, ast.Attribute)
                else node.id
                if isinstance(node, ast.Name)
                else None
            )
            if name in RANDOM_NAMES:
                line = getattr(node, "lineno", 0)
                offenders.append(f"{path.relative_to(CORE)}:{line} {name}")
        if "random" in imported_modules(path):
            offenders.append(f"{path.relative_to(CORE)} imports random")
    assert offenders == []


def test_experiments_package_exists() -> None:
    assert (EXPERIMENTS / "__init__.py").is_file()
