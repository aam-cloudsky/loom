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
    ROOT / "docs" / "service.md",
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


# Output folders written by an example (examples/<name>/output/) are ignored by
# git, so they exist only where the example was run. A reference to one is
# valid when the example that writes it exists.
GENERATED_OUTPUT = re.compile(r"examples/(\w+)/output(?:/[\w./-]*)?")


def referenced_path_exists(path: str, root: Path = ROOT) -> bool:
    """Whether a path cited in a document exists, or is the output of an example."""

    candidates = [root / path, root / "src" / "loom" / path]
    if any(c.exists() for c in candidates):
        return True
    generated = GENERATED_OUTPUT.fullmatch(path)
    return (
        generated is not None
        and (root / "examples" / generated.group(1) / "run.py").is_file()
    )


def test_output_of_an_example_counts_only_when_the_example_exists(
    tmp_path: Path,
) -> None:
    (tmp_path / "examples" / "demo").mkdir(parents=True)
    (tmp_path / "examples" / "demo" / "run.py").write_text("")
    (tmp_path / "src" / "loom").mkdir(parents=True)
    assert referenced_path_exists("examples/demo/output/", tmp_path)
    assert referenced_path_exists("examples/demo/output/report.md", tmp_path)
    assert not referenced_path_exists("examples/other/output/", tmp_path)
    assert not referenced_path_exists("examples/demo/missing.py", tmp_path)
    assert not referenced_path_exists("src/loom/missing.py", tmp_path)


@pytest.mark.parametrize("document", DOCS, ids=lambda p: str(p.relative_to(ROOT)))
def test_referenced_source_files_exist(document: Path) -> None:
    text = document.read_text()
    for path in set(re.findall(r"`((?:src/loom|examples|docs|tests)/[\w/.-]+)`", text)):
        assert referenced_path_exists(path), f"{document.name}: {path}"
