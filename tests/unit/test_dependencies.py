import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    "dependency_script", Path(__file__).resolve().parents[2] / "scripts/dependencies.py"
)
dependencies = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dependencies)


def test_resolution_prioritizes_explicit_override_then_submodule_then_sibling(tmp_path):
    item = {
        "env": "MMC_TEST_PATH",
        "submodule_path": "third_party/example",
        "local_path": "../example",
    }
    submodule = tmp_path / item["submodule_path"]
    submodule.mkdir(parents=True)
    assert dependencies.resolve(item, tmp_path, {}) == (tmp_path / "../example").resolve()
    (submodule / ".git").write_text("gitdir: elsewhere")
    assert dependencies.resolve(item, tmp_path, {}) == submodule
    assert dependencies.resolve(item, tmp_path, {"MMC_TEST_PATH": "custom"}) == tmp_path / "custom"
