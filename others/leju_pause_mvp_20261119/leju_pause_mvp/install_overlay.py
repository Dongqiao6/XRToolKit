"""Check the reviewed ROS 2 workspace sources and optionally install the overlays."""

import argparse
import hashlib
import json
from pathlib import Path
import sys


HERE = Path(__file__).resolve().parent


def canonical(path):
    return path.read_bytes().replace(b"\r\n", b"\n")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def pending_changes(workspace):
    overlay = HERE / "driver_overlay"
    manifest = json.loads((overlay / "source_sha256.json").read_text(encoding="utf-8"))
    source = (workspace / "src").resolve(strict=True)
    if not source.is_relative_to(workspace.resolve()):
        raise ValueError("workspace src points outside the selected workspace")
    pending = []
    for name, expected in manifest.items():
        target = source / name
        if not (source / Path(name).parts[0] / "package.xml").is_file():
            raise ValueError(f"ROS package missing under {source}: {Path(name).parts[0]}")
        if not target.resolve().is_relative_to(source):
            raise ValueError(f"overlay target escapes workspace src: {target}")
        replacement = canonical(overlay / name)
        if target.is_file():
            current = canonical(target)
            if current == replacement:
                print(f"already applied  {name}")
                continue
            current_digest = digest(current)
        elif target.exists():
            raise ValueError(f"overlay target is not a file: {target}")
        else:
            current_digest = None
        if current_digest != expected:
            raise ValueError(f"reviewed source differs for {name}; got {current_digest}, expected {expected}")
        print(f"ready to apply    {name}")
        pending.append((target, replacement))
    return pending


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True, help="demo workspace with src/ and package.xml files")
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args(argv)
    try:
        pending = pending_changes(args.workspace.resolve())
        if args.apply:
            for target, contents in pending:
                target.parent.mkdir(parents=True, exist_ok=True)
                temporary = target.with_name(target.name + ".leju_mvp_pending")
                with temporary.open("xb") as file:
                    file.write(contents)
                temporary.replace(target)
            print(f"Installed {len(pending)} overlay files. Rebuild the ROS workspace.")
        else:
            print(f"Source check passed, {len(pending)} eligible overlays.")
    except (OSError, ValueError) as exc:
        print(f"Overlay check failed: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
