"""Layer rules.

The core never imports loom.experiments or loom.service, and holds no
randomness. The experiment toolset never imports loom.service. The web
packages of the ``service`` extra are imported only by the application of the
service, so ``import loom`` works without the extra installed.
"""

import ast
import subprocess
import sys
from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "src" / "loom"
EXPERIMENTS = CORE / "experiments"
SERVICE = CORE / "service"
WEB_PACKAGES = ("fastapi", "starlette", "uvicorn", "websockets", "httpx", "httpx2")
WEB_MODULES = {SERVICE / "app.py", SERVICE / "__main__.py"}
RANDOM_NAMES = {"random", "default_rng", "SeedSequence", "Generator", "PCG64"}


def core_modules() -> list[Path]:
    return [
        p
        for p in CORE.rglob("*.py")
        if EXPERIMENTS not in p.parents and SERVICE not in p.parents
    ]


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


def test_core_and_experiments_do_not_import_the_service() -> None:
    offenders = [
        str(p.relative_to(CORE))
        for p in CORE.rglob("*.py")
        if SERVICE not in p.parents
        and any(m.startswith("loom.service") for m in imported_modules(p))
    ]
    assert offenders == []


def test_web_packages_are_imported_only_by_the_application_of_the_service() -> None:
    offenders = [
        str(p.relative_to(CORE))
        for p in CORE.rglob("*.py")
        if p not in WEB_MODULES
        and any(
            m == package or m.startswith(package + ".")
            for m in imported_modules(p)
            for package in WEB_PACKAGES
        )
    ]
    assert offenders == []


def test_loom_imports_without_the_web_packages() -> None:
    """``import loom`` and the session of the service work without the extra."""

    blocked = "".join(f"sys.modules[{p!r}] = None\n" for p in WEB_PACKAGES)
    code = (
        "import sys\n" + blocked + "import loom\n"
        "import loom.service\n"
        "import loom.service.pacing\n"
        "assert 'loom.service' not in loom.__dict__.get('__all__', [])\n"
    )
    subprocess.run([sys.executable, "-c", code], check=True)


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


def test_service_package_exists() -> None:
    assert (SERVICE / "__init__.py").is_file()
