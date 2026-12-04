"""Repository path resolution shared by launch and command-line diagnostics."""

import os
from pathlib import Path


def resolve(item, root, environ=None):
    environ = os.environ if environ is None else environ
    root = Path(root).resolve()
    submodule = (root / item["submodule_path"]).resolve()
    if not submodule.is_relative_to(root):
        raise ValueError("dependency path must remain inside this workspace")
    override = environ.get(item.get("env", ""))
    if override and (root / Path(override).expanduser()).resolve() != submodule:
        raise ValueError("external dependency override is disabled; use the declared submodule")
    return submodule
