"""Archive the original bytes of a signed setup review in the robot's private notebook."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile


def archive(notebook, embodiment, receipt):
    raw = receipt.read_bytes()
    doc = json.loads(raw)
    serial = doc["robot_serial"]
    for component in (embodiment, serial):
        if not isinstance(component, str) or not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]*", component):
            raise ValueError("Invalid embodiment or serial.")
    name = doc.get("reviewer")
    if doc.get("reviewed") is not True or not isinstance(name, str) or name.strip().lower() in {"", "y", "yes", "n", "no"}:
        raise ValueError("Expected an identified reviewer. Preserve partial decisions as recorded.")
    root = notebook.resolve(strict=True)
    dest = root / "hardware" / embodiment / serial / "reviews"
    if not dest.resolve().is_relative_to(root):
        raise ValueError("Review directory must be inside the notebook.")
    dest.mkdir(parents=True, exist_ok=True)
    path = dest / (hashlib.sha256(raw).hexdigest() + ".json")
    with tempfile.NamedTemporaryFile(dir=dest) as temp:
        temp.write(raw)
        temp.flush()
        try:
            os.link(temp.name, path)
        except FileExistsError:
            if path.is_symlink() or path.read_bytes() != raw:
                raise ValueError(f"Conflicting review at {path}")
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--notebook", type=Path, required=True)
    parser.add_argument("--embodiment", required=True)
    parser.add_argument("receipt", type=Path)
    args = parser.parse_args()
    print(archive(args.notebook, args.embodiment, args.receipt))
