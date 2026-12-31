#!/usr/bin/env python3
"""Builds the native Superdex libraries with CMake and stages them for the superdex_physics and
superdex_robotics modules.

    python3 modules/superdex_physics/build_superdex.py [--superdex-dir DIR] [--precision single|double]

The Superdex checkout is only read. Everything is written under `bin/build_deps/`, next to Godot's
other optional dependencies:

    superdex_build/<precision>/     CMake build tree, kept for incremental builds.
    superdex/<precision>/include/   Public headers.
    superdex/<precision>/lib/       Shared libraries, copied into `bin/` by the module's SCsub.
    superdex/<precision>/build_info.json

Needs CMake 3.25+ and Ninja, on PATH or in the checkout's `.venv`, and AppleClang 21+.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

# The Superdex commit that the module is written against.
SUPERDEX_COMMIT = "497f18f419fe1daab95bf4403d87000a9ff09e78"

# Same as Godot's minimum for macOS arm64, see `platform/macos/detect.py`.
MACOS_DEPLOYMENT_TARGET = "13.0"

GODOT_ROOT = Path(__file__).resolve().parents[2]
DEPS_DIR = GODOT_ROOT / "bin" / "build_deps"

MOCHI = "superdex_physics/libraries/mochi"
INCLUDE_TREES = [
    f"{MOCHI}/mochi_core/include",
    f"{MOCHI}/mochi_physics/include",
    "superdex_physics/include",
    "superdex_robotics/include",
]


def fail(message: str) -> None:
    sys.exit(f"error: {message}")


def run(command: list) -> None:
    command = [str(arg) for arg in command]
    print("$ " + " ".join(command), flush=True)
    if subprocess.run(command).returncode != 0:
        fail(f"{command[0]} failed.")


def git(superdex_dir: Path, *args: str) -> str:
    return subprocess.run(["git", "-C", superdex_dir, *args], capture_output=True, text=True, check=True).stdout.strip()


def find_tool(name: str, superdex_dir: Path) -> str:
    path = shutil.which(name) or shutil.which(name, path=str(superdex_dir / ".venv" / "bin"))
    if not path:
        fail(f"{name} not found on PATH or in {superdex_dir / '.venv'}.")
    return path


def check_checkout(superdex_dir: Path, allow_unpinned: bool) -> str:
    if not (superdex_dir / MOCHI / "CMakeLists.txt").is_file():
        fail(f"{superdex_dir} is not a Superdex checkout. Pass --superdex-dir or set SUPERDEX_DIR.")
    commit = git(superdex_dir, "rev-parse", "HEAD")
    problem = ""
    if commit != SUPERDEX_COMMIT:
        problem = f"{superdex_dir} is at {commit[:9]}, but the module is pinned to {SUPERDEX_COMMIT[:9]}"
    elif git(superdex_dir, "status", "--porcelain", "--untracked-files=no"):
        problem = f"{superdex_dir} has uncommitted changes"
        commit += "-dirty"
    if problem and not allow_unpinned:
        fail(f"{problem}. Pass --allow-unpinned to build it anyway.")
    if problem:
        print(f"warning: {problem}.")
    return commit


def build(superdex_dir: Path, build_dir: Path, double: bool, jobs: int) -> None:
    cmake = find_tool("cmake", superdex_dir)
    options = {
        "CMAKE_BUILD_TYPE": "Release",
        "CMAKE_MAKE_PROGRAM": find_tool("ninja", superdex_dir),
        "CMAKE_OSX_ARCHITECTURES": "arm64",
        # Don't let the staged libraries look for each other in the build tree.
        "CMAKE_SKIP_BUILD_RPATH": "ON",
        "CMAKE_OSX_DEPLOYMENT_TARGET": MACOS_DEPLOYMENT_TARGET,
        "MOCHI_BUILD_SHARED": "ON",
        # Studio's `.mochi.h5` collision models need HDF5.
        "MOCHI_USE_HDF5": "ON",
        "MOCHI_USE_DOUBLE_PRECISION": "ON" if double else "OFF",
        "MOCHI_BUILD_DEBUGGER": "OFF",
        "MOCHI_BUILD_TESTS": "OFF",
        "MOCHI_USE_PYBIND": "OFF",
        "MOCHI_USE_TRACY": "OFF",
        "SUPERDEX_BUILD_ROBOTICS": "ON",
        # Only for controllers of real robots, and it needs Boost.
        "SUPERDEX_BUILD_CONTROL": "OFF",
        "SUPERDEX_BUILD_RECORDER": "OFF",
    }
    run(
        [cmake, "-S", superdex_dir, "-B", build_dir, "-G", "Ninja"]
        + [f"-D{name}={value}" for name, value in options.items()]
    )
    run([cmake, "--build", build_dir, "--parallel", jobs, "--target", "mochi_physics", "marl", "superdex_robotics"])


def stage(superdex_dir: Path, build_dir: Path, stage_dir: Path, info: dict) -> None:
    if stage_dir.exists():
        shutil.rmtree(stage_dir)
    for tree in INCLUDE_TREES:
        shutil.copytree(superdex_dir / tree, stage_dir / "include", dirs_exist_ok=True)

    # Libraries refer to each other by install name, so stage them under that name.
    lib_dir = stage_dir / "lib"
    lib_dir.mkdir(parents=True)
    suffix = "_double" if info["precision"] == "double" else ""
    for name in (f"libmochi_physics{suffix}.dylib", "libmarl.dylib", f"libsuperdex_robotics{suffix}.dylib"):
        found = [path for path in build_dir.rglob(name) if path.is_file()]
        if len(found) != 1:
            fail(f"expected one {name} under {build_dir}, found {len(found)}.")
        install_name = subprocess.run(
            ["otool", "-D", found[0]], capture_output=True, text=True, check=True
        ).stdout.splitlines()[-1]
        staged = lib_dir / os.path.basename(install_name)
        shutil.copy2(found[0].resolve(), staged)
        info["robotics_libraries" if name.startswith("libsuperdex_robotics") else "libraries"].append(staged.name)

    shutil.copy2(superdex_dir / "LICENSE", stage_dir / "LICENSE")
    # Written last: its presence means that staging completed.
    (stage_dir / "build_info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Build and stage Superdex for the Superdex modules.")
    parser.add_argument(
        "--superdex-dir",
        type=Path,
        default=Path(os.getenv("SUPERDEX_DIR", GODOT_ROOT.parent / "project_superdex")),
        help="Superdex checkout (default: $SUPERDEX_DIR, or project_superdex next to this repository)",
    )
    parser.add_argument("--precision", choices=["single", "double"], default="single", help="must match Godot's")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--allow-unpinned", action="store_true", help="build a commit other than the pinned one")
    args = parser.parse_args()

    if platform.system() != "Darwin" or platform.machine() != "arm64":
        fail("only macOS on Apple Silicon is supported so far.")

    superdex_dir = args.superdex_dir.resolve()
    commit = check_checkout(superdex_dir, args.allow_unpinned)
    build_dir = DEPS_DIR / "superdex_build" / args.precision
    stage_dir = DEPS_DIR / "superdex" / args.precision
    build(superdex_dir, build_dir, args.precision == "double", args.jobs)
    info = {
        "commit": commit,
        "platform": "macos",
        "arch": "arm64",
        "precision": args.precision,
        "libraries": [],
        "robotics_libraries": [],
    }
    stage(superdex_dir, build_dir, stage_dir, info)
    print(f"Staged Superdex {commit[:9]} ({args.precision} precision) in {stage_dir}")


if __name__ == "__main__":
    main()
