"""Regenerate the entry from the module snapshots checked into this BSP."""

import os
import shutil
import subprocess
import sys
from importlib import metadata
from pathlib import Path


def generate():
    import yaml
    from xrobot.generate_main import generate as generate_entry
    from xrobot.module_parser import module_record
    from xrobot.project import Project
    from xrobot.type_index import module_headers

    project = Project(Path(__file__).resolve().parents[1])
    config = project.default_config
    modules = {}
    for identity in yaml.safe_load(project.lock.read_bytes())["modules"]:
        folder = (project.modules_dir / identity).resolve()
        if project.modules_dir not in folder.parents:
            raise ValueError(f"Module outside Modules/: {identity}")
        modules[identity] = module_record(identity, folder)

    # The official digest hashes these inputs byte for byte. Preserve edits
    # while applying the checkout policy to files left over from older clones.
    for path in [config, project.lock, *module_headers(modules)]:
        if not path.resolve().is_relative_to(project.root):
            raise ValueError(f"Input outside the project: {path}")
        data = path.read_bytes()
        if b"\r\n" in data:
            path.write_bytes(data.replace(b"\r\n", b"\n"))
    generate_entry(project, config, modules=modules)
    print("Generated User/xrobot_main.hpp from the module snapshots.")


def main():
    try:
        version = metadata.version("xrobot")
    except metadata.PackageNotFoundError:
        version = None
    if version == "1.0.1":
        generate()
        return 0

    # pipx installs the CLI in a separate Python environment.
    if shutil.which("pipx"):
        result = subprocess.run(
            ["pipx", "environment", "--value", "PIPX_LOCAL_VENVS"],
            capture_output=True, text=True,
        )
        if result.returncode == 0:
            python = Path(result.stdout.strip()) / "xrobot" / (
                "Scripts/python.exe" if os.name == "nt" else "bin/python"
            )
            if python.is_file() and python.absolute() != Path(sys.executable).absolute():
                return subprocess.call([str(python), __file__])
    raise ValueError("Install the generator in Python 3.10+: python -m pip install xrobot==1.0.1")


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError) as error:
        sys.exit(str(error))
