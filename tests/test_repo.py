"""Smoke tests for the RIKO repository.

These check that the repo is complete and internally consistent. They do NOT run the
CAD build, training or hardware code (those need heavy dependencies and a GPU).
Run:  pip install pytest && pytest -q tests/
"""
import ast
import pathlib
import re

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = ROOT / "source"


def _py_files():
    return sorted(p for d in ("source", "training", "tests") for p in (ROOT / d).rglob("*.py"))


@pytest.mark.parametrize("path", _py_files(), ids=lambda p: str(p.relative_to(ROOT)))
def test_python_file_parses(path):
    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


@pytest.mark.parametrize("name", ["README.md", "LICENSE", ".gitignore", "source/requirements.txt", "training/requirements.txt"])
def test_root_files_exist(name):
    assert (ROOT / name).is_file(), f"missing {name}"


@pytest.mark.parametrize("script", ["source/build_all.sh", "source/chk.sh"])
def test_build_script_references_exist(script):
    text = (ROOT / script).read_text(encoding="utf-8")
    refs = set(re.findall(r"([A-Za-z0-9_./-]+\.(?:py|sh))", text))
    missing = []
    for ref in refs:
        name = pathlib.Path(ref).name
        if not any((d / name).exists() for d in (SOURCE, SOURCE / "viewer", ROOT / "training")):
            missing.append(ref)
    assert not missing, f"{script} calls files that are not in the repo: {sorted(missing)}"


def test_policy_artifacts_present():
    for name in ["walk.onnx", "walk_model.pt", "exam.txt"]:
        assert (ROOT / "training" / "policy" / name).is_file(), name


def test_model_files_present():
    for name in ["humanoid_v3.xml", "humanoid_v3.urdf", "params.py", "contract.py"]:
        assert (ROOT / "training" / "robot" / name).is_file(), name


def test_viewer_has_no_hinglish_labels():
    """Visible viewer text must be English (the built viewer and its source)."""
    hinglish = re.compile(r"\b(Chhaati|Kandhe|Ghutna|Kohni|Takhna|Kalai|Haath|Sir ka|Poora|Chalao)\b")
    for p in [ROOT / "viewer" / "RIKO_viewer.html", SOURCE / "viewer" / "info.js", SOURCE / "viewer" / "index.html"]:
        hits = hinglish.findall(p.read_text(encoding="utf-8"))
        assert not hits, f"{p.relative_to(ROOT)} still has: {sorted(set(hits))[:10]}"
