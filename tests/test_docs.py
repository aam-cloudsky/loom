"""Documentation stays in sync with the code (examples run, links resolve)."""

import contextlib
import io
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DOCS = [
    ROOT / "README.md",
    ROOT / "docs" / "README.md",
    ROOT / "docs" / "architecture.md",
    ROOT / "docs" / "equations.md",
    ROOT / "docs" / "model.md",
    ROOT / "docs" / "model_conformance.md",
    ROOT / "examples" / "README.md",
]


def test_readme_first_run_prints_the_documented_output(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    text = (ROOT / "README.md").read_text()
    code = re.search(r"```python\n(.*?)```", text, re.S)
    expected = re.search(r"Output:\n\n```text\n(.*?)```", text, re.S)
    assert code is not None and expected is not None
    monkeypatch.chdir(ROOT)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        exec(compile(code.group(1), "README.md", "exec"), {})
    assert out.getvalue() == expected.group(1)


@pytest.mark.parametrize("document", DOCS, ids=lambda p: str(p.relative_to(ROOT)))
def test_relative_links_resolve(document: Path) -> None:
    text = document.read_text()
    for target in re.findall(r"\]\(([^)]+)\)", text):
        if target.startswith(("http://", "https://", "#")):
            continue
        path = target.split("#", 1)[0]
        assert (document.parent / path).exists(), f"{document.name}: {target}"


@pytest.mark.parametrize("document", DOCS, ids=lambda p: str(p.relative_to(ROOT)))
def test_referenced_source_files_exist(document: Path) -> None:
    text = document.read_text()
    for path in set(re.findall(r"`((?:src/loom|examples|docs|tests)/[\w/.-]+)`", text)):
        candidates = [ROOT / path, ROOT / "src" / "loom" / path]
        assert any(c.exists() for c in candidates), f"{document.name}: {path}"
