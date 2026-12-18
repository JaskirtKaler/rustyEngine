"""Check the actual Cargo archive and optionally build path-remapped executables."""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import tarfile

ROOT = Path(__file__).resolve().parents[1]
TARGET = ROOT / "target" / "distribution"
# Independent of Cargo.toml so an accidental expansion of 'include' fails CI.
ALLOWED = re.compile(
    r"(?:LICENSE|README\.md|Cargo\.(?:toml(?:\.orig)?|lock)|\.cargo_vcs_info\.json"
    r"|(?:src|examples|tests)/[a-z0-9_/-]+\.rs|src/materials/reference\.json"
    r"|src/robotics/reference\.sha256|tests/fixtures/d03_tick3\.json"
    r"|assets/agents/forest-scout-v1\.json"
    r"|assets/damage/recovery-(?:roll|clean)\.json"
    r"|assets/damage/e08-(?:wet|protected|leak|flood|left|low|empty)\.json"
    r"|assets/damage/f07-(?:endurance|loop)\.json"
    r"|assets/damage/c06-(?:seawater|freshwater|brackish|impact)\.json"
    r"|assets/damage/b05-(?:roll|separation)\.json"
    r"|assets/damage/w04-(?:demo|forest)\.json"
    r"|assets/damage/d03-(?:corner|drive|level)\.json"
    r"|assets/robots/rover_mk1/(?:README\.md|robot\.toml|robot\.resolved\.json|rover\.glb))"
)
REQUIRED = {
    "src/adaptive.rs", "src/adaptive/onboard.rs", "src/training_camera.rs", "examples/forest_agent/adaptive.rs",
    "examples/train_forest.rs", "examples/train_forest/task.rs",
    "assets/damage/e08-flood.json", "assets/agents/forest-scout-v1.json",
    "examples/forest_recovery.rs",
    "assets/damage/recovery-roll.json", "assets/damage/recovery-clean.json",
    "examples/rail_fea.rs", "examples/rail_fea/solver.rs",
    "examples/rail_fea/case.rs", "examples/rail_fea/analysis.rs",
    "assets/damage/e08-wet.json", "assets/damage/e08-protected.json", "assets/damage/e08-leak.json",
    "assets/damage/e08-left.json", "assets/damage/e08-low.json", "assets/damage/e08-empty.json",
    "assets/damage/f07-endurance.json", "assets/damage/f07-loop.json",
    "assets/damage/c06-impact.json", "assets/damage/c06-seawater.json", "assets/damage/c06-freshwater.json", "assets/damage/c06-brackish.json",
    "assets/damage/b05-roll.json", "assets/damage/b05-separation.json",
    "assets/damage/w04-forest.json", "assets/damage/w04-demo.json",
    "LICENSE", "src/robotics/reference.sha256", "src/materials/reference.json",
    "assets/robots/rover_mk1/rover.glb", "assets/robots/rover_mk1/robot.toml",
    "assets/robots/rover_mk1/robot.resolved.json", "tests/fixtures/d03_tick3.json",
}


def check_bytes(data, label):
    # Redact the matching string. The approved copyright line is part of LICENSE.
    for path in (str(ROOT), str(Path.home()), "/Users/", "/home/", "\\Users\\"):
        for encoding in ("utf-8", "utf-16-le"):
            if path.encode(encoding) in data:
                raise SystemExit(f"private path in {label}")


def package():
    metadata = json.loads(subprocess.check_output(
        ["cargo", "metadata", "--locked", "--no-deps", "--format-version", "1"]
    ))
    version = metadata["packages"][0]["version"]
    name = f"rusty-engine-{version}"
    subprocess.run(["cargo", "package", "--locked", "--allow-dirty", "--no-verify",
                    "--target-dir", TARGET], check=True)
    found = set()
    with tarfile.open(TARGET / "package" / f"{name}.crate") as archive:
        for member in archive:
            prefix, _, path = member.name.partition("/")
            if (prefix != name or not member.isfile() or not ALLOWED.fullmatch(path)
                    or path in found or member.size > 16 * 1024 * 1024):
                raise SystemExit("unexpected Cargo entry, review cargo package --list locally")
            found.add(path)
            data = archive.extractfile(member).read()
            check_bytes(data, path)
            if path == "LICENSE" and data != (ROOT / "LICENSE").read_bytes():
                raise SystemExit("distribution license differs from the original")
    if REQUIRED - found:
        raise SystemExit(f"missing package files: {sorted(REQUIRED - found)}")
    print(f"Checked {len(found)} package entries")


def binaries():
    # Encoded arguments preserve spaces in the checkout and user directories.
    flags = ["--remap-path-prefix=" + str(Path.home()) + "=/builder",
             "--remap-path-prefix=" + str(ROOT) + "=/project"]
    env = dict(os.environ, CARGO_ENCODED_RUSTFLAGS="\x1f".join(flags),
               CARGO_PROFILE_RELEASE_STRIP="symbols")
    jobs = [
        ("mcp-client",
         ["--bin", "rusty-engine-mcp", "--example", "forest_agent",
          "--example", "rail_fea", "--example", "forest_recovery", "--example", "train_forest"],
         ["rusty-engine-mcp", "examples/forest_agent", "examples/rail_fea", "examples/forest_recovery",
          "examples/train_forest"]),
        ("agent-viewer", ["--bin", "rusty-engine"], ["rusty-engine"]),
    ]
    for features, options, names in jobs:
        subprocess.run(["cargo", "build", "--locked", "--release", "--target-dir", TARGET,
                        "--no-default-features", "--features", features, *options],
                       env=env, check=True)
        for name in names:
            path = TARGET / "release" / (name + (".exe" if os.name == "nt" else ""))
            check_bytes(path.read_bytes(), name)
            print(f"Checked {name}", flush=True)


if __name__ == "__main__":
    os.chdir(ROOT)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binaries", action="store_true", help="also build and scan release executables")
    args = parser.parse_args()
    if args.binaries:
        binaries()
    package()
