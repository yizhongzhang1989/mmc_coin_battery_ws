import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    "dependency_script", Path(__file__).resolve().parents[2] / "scripts/dependencies.py"
)
dependencies = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dependencies)


def test_missing_submodule_never_falls_back_to_external_worktree(tmp_path):
    item = {
        "env": "MMC_TEST_PATH",
        "submodule_path": "third_party/example",
        "local_path": "../example",
    }
    assert dependencies.resolve(item, tmp_path, {}) == tmp_path / "third_party/example"


def test_external_override_is_rejected_but_matching_submodule_is_allowed(tmp_path):
    item = {"env": "MMC_TEST_PATH", "submodule_path": "third_party/example"}
    with pytest.raises(ValueError, match="external dependency"):
        dependencies.resolve(item, tmp_path, {"MMC_TEST_PATH": "../example"})
    expected = tmp_path / "third_party/example"
    assert dependencies.resolve(item, tmp_path, {"MMC_TEST_PATH": str(expected)}) == expected


def test_symlink_cannot_escape_workspace(tmp_path):
    (tmp_path / "outside").symlink_to(tmp_path.parent, target_is_directory=True)
    with pytest.raises(ValueError, match="inside this workspace"):
        dependencies.resolve({"submodule_path": "outside"}, tmp_path, {})
