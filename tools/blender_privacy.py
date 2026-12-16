"""Check published model data and documentation PNGs without opening Blender."""

import argparse
import json
from pathlib import Path
import re
import struct
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
MK1 = ROOT / "assets/robots/rover_mk1/rover.blend"
# A Blender project-relative assignment overwrites the first three bytes of
# the old directory, including the terminating NUL of the new value.
HOME = re.compile(rb"(?:[/\\](?:Users|home)|//\x00(?:ers|me|Users))[/\\]", re.IGNORECASE)
MAX_BYTES = 64 * 1024 * 1024


def check_paths(data):
    home = Path.home()
    if HOME.search(data) or (home.name and str(home).encode() in data):
        raise ValueError("contains a home directory")


def check_scene(path):
    with path.open("rb", buffering=0) as stream:
        if stream.read(4) == b"\x28\xb5\x2f\xfd":
            # Check the whole scene, including concatenated Zstandard frames.
            stream.seek(0)
            with subprocess.Popen(
                ["zstd", "-qdc"], stdin=stream, stdout=subprocess.PIPE
            ) as decoder:
                data = decoder.stdout.read(MAX_BYTES + 1)
                if len(data) > MAX_BYTES:
                    decoder.kill()
                    raise ValueError("expanded scene exceeds scan limit")
                if decoder.wait():
                    raise ValueError("invalid Zstandard scene")
        else:
            stream.seek(0)
            data = stream.read(MAX_BYTES + 1)
    if not data.startswith(b"BLENDER") or len(data) > MAX_BYTES:
        raise ValueError("unsupported or oversized scene")
    check_paths(data)


def check_glb(path):
    data = path.read_bytes()
    check_paths(data)
    length, kind = struct.unpack_from("<I4s", data, 12)
    if data[:4] != b"glTF" or kind != b"JSON":
        raise ValueError("invalid GLB")
    model = json.loads(data[20:20 + length])
    if any("uri" in item for k in ("buffers", "images") for item in model.get(k, [])):
        raise ValueError("GLB resources must be embedded")


def check_png(path):
    data = path.read_bytes()
    if not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("invalid PNG")
    offset = 8
    while offset + 12 <= len(data):
        size, kind = struct.unpack_from(">I4s", data, offset)
        offset += size + 12
        if kind in {b"tEXt", b"iTXt", b"zTXt", b"eXIf", b"tIME"}:
            raise ValueError("remove PNG text, EXIF and timestamp metadata")
        if kind == b"IEND" and offset == len(data):
            return
    raise ValueError("invalid PNG chunk boundaries")


def clean_mk1():
    """Run only on a trusted, self-contained copy of the MK1."""
    import bpy

    if MK1.is_symlink() or not MK1.is_file():
        raise ValueError("expected regular MK1 scene")
    opened = bpy.ops.wm.open_mainfile(filepath=str(MK1), use_scripts=False)
    if "FINISHED" not in opened or "Rover_MK1" not in bpy.data.objects:
        raise ValueError("could not open the MK1 scene")
    objects = set(bpy.data.objects.keys())
    for screen in bpy.data.screens:
        for area in screen.areas:
            for space in area.spaces:
                if space.type == "FILE_BROWSER" and space.params:
                    # A short assignment alone leaves the old login after the
                    # NUL terminator in Blender 5.3's 1024-byte directory field.
                    space.params.directory = b" " * 1023
                    space.params.directory = b"//"
    with tempfile.TemporaryDirectory(dir=MK1.parent) as temp:
        clean = Path(temp) / MK1.name
        saved = bpy.ops.wm.save_as_mainfile(
            filepath=str(clean), copy=True, compress=True, relative_remap=False
        )
        if "FINISHED" not in saved:
            raise ValueError("could not save a clean copy")
        check_scene(clean)
        reopened = bpy.ops.wm.open_mainfile(filepath=str(clean), use_scripts=False)
        if "FINISHED" not in reopened or set(bpy.data.objects.keys()) != objects:
            raise ValueError("could not verify objects in the clean copy")
        clean.replace(MK1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clean-mk1", action="store_true",
                        help="resave the trusted MK1 scene with cleared browser directories")
    if parser.parse_args().clean_mk1:
        clean_mk1()
    checks = {".blend": check_scene, ".glb": check_glb, ".png": check_png}
    for folder in ("assets", "docs"):
        for path in sorted((ROOT / folder).rglob("*")):
            check = checks.get(path.suffix.lower())
            if check:
                if path.is_symlink() or not path.is_file() or path.stat().st_size > MAX_BYTES:
                    raise SystemExit("expected regular asset of at most 64 MiB")
                print("Checking", path.relative_to(ROOT), flush=True)
                try:
                    check(path)
                except (ValueError, struct.error) as error:
                    raise SystemExit(str(error)) from None


if __name__ == "__main__":
    main()
