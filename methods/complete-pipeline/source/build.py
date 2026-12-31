"""Rebuild an experiment variant from its reviewed desk recipe."""
import argparse
from hashlib import file_digest
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic

SOURCE = Path(__file__).resolve().parent
VARIANTS = ("baseline", "static-revision", "newton-revision")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("variant", choices=VARIANTS)
    parser.add_argument("output", type=Path)
    parser.add_argument("--blender", required=True, type=Path, help="Blender 5.3 executable")
    parser.add_argument("--video", type=Path, help="Original clip for optional SHA-256 verification")
    parser.add_argument("--input-sha256", help="Expected SHA-256 when --video is provided")
    args = parser.parse_args()
    if bool(args.video) != bool(args.input_sha256):
        parser.error("Provide --video and --input-sha256 together to verify a clip.")
    blender = args.blender.resolve()
    if not blender.is_file() or not os.access(blender, os.X_OK):
        parser.error("The Blender executable could not be opened.")
    if args.video:
        with args.video.open("rb") as video:
            if file_digest(video, "sha256").hexdigest() != args.input_sha256.lower():
                parser.error("The input clip has a different SHA-256.")
    destination = args.output.resolve()
    if destination.exists():
        parser.error("The output directory must be new.")
    destination.mkdir(parents=True)
    start = monotonic()
    with TemporaryDirectory(prefix="m_experiments-desk-rebuild-") as scratch:
        stage = Path(scratch).resolve()
        recipe = stage / "geometry"
        shutil.copytree(SOURCE / "baseline", recipe)
        if args.variant != "baseline":
            patch = SOURCE / args.variant / "changes.patch"
            subprocess.run(["patch", "-s", "-p1", "-i", str(patch)], cwd=recipe, check=True)

        env = dict(os.environ, BLENDER_USER_RESOURCES=str(stage / "blender-config"))
        cmd = [str(blender), "-b", "--factory-startup", "--offline-mode", "--disable-autoexec",
               "-t", "4", "--python-exit-code", "1", "-P", "geometry/model.py"]
        sandbox = Path("/usr/bin/sandbox-exec")
        if sandbox.is_file():
            # On macOS retain the experiment's isolation of Blender from the
            # checkout, final output directory and network.
            deny = " ".join(f"(subpath {json.dumps(str(p))})" for p in (SOURCE, destination))
            profile = f"(version 1)(allow default)(deny network*)(deny file-read-data file-write* {deny})"
            cmd = [str(sandbox), "-p", profile, *cmd]
        with (destination / "Blender-build.log").open("w") as log:
            subprocess.run(cmd, cwd=stage, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
        shutil.copytree(stage / "scene/Assets/Generated", destination / "Assets/Generated")

        assembly_env = dict(os.environ)
        pythonpath = assembly_env.get("PYTHONPATH")
        assembly_env["PYTHONPATH"] = str(SOURCE) + (os.pathsep + pythonpath if pythonpath else "")
        subprocess.run([sys.executable, "-B", str(recipe / "assemble_cold_desk.py"),
                        str(destination), str(recipe / "Review.json")],
                       check=True, env=assembly_env)
    print(f"Stage and resources written to {destination} in {monotonic()-start:.2f}s.")


if __name__ == "__main__":
    main()
