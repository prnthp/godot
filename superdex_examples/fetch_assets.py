#!/usr/bin/env python3
"""Copies the robots and prefabs that the examples use from a checkout of Project SuperDex.

    python3 fetch_assets.py [path to project_superdex]

Without a path, it looks for `project_superdex` next to the folder of the Godot repository. Only what the files below
refer to is copied, together with its licenses. The copies go to the `assets` folder, which isn't part of the repository.
"""

import json
import shutil
import sys
from pathlib import Path

FILES = [
    "bots/arm_hand_combos/fr3_v2_2f_85/fr3_v2_2f_85.superdex_bot",
    "bots/arm_hand_combos/fr3_v2_wuji2_beta1/right/fr3_v2_wuji2_beta1_right.superdex_bot",
    "bots/hands/wuji_hand2_2/left/wuji_hand2_2_soft_pads_left.superdex_bot",
    "bots/hands/wuji_hand2_2/right/wuji_hand2_2_right.superdex_bot",
    "bots/hands/wuji_hand2_2/right/wuji_hand2_2_skinned_right.superdex_bot",
    "prefabs/kitchen/kitchen.mochi_prefab",
    "prefabs/omega_nist/gears/gear_assembly.superdex_prefab",
    "prefabs/omega_nist/screws_nuts/m16x2.superdex_prefab",
    "prefabs/plastic_bag/plastic_bag_with_spheres.superdex_prefab",
    "prefabs/rubber_duck/rubber_duck.superdex_prefab",
    "prefabs/speed_cube_3x3/speed_cube_3x3.superdex_prefab",
    "prefabs/tshirt/tshirt.superdex_prefab",
    "prefabs/workbench/workbench.superdex_prefab",
    "tasks/wuji_reorient/wuji_arm_reorient_fr3_wuji22_skinned_rigidtips.superdex_scene",
]
LEGAL = ("LICENSE", "NOTICE", "README")


def get_strings(value):
    if isinstance(value, str):
        yield value
    elif isinstance(value, dict):
        for item in value.values():
            yield from get_strings(item)
    elif isinstance(value, list):
        for item in value:
            yield from get_strings(item)


def find_root(path, assets):
    for folder in path.parents:
        if (folder / ".superdex_root").exists():
            return folder
        if folder == assets:
            break
    return path.parent


def main():
    project = Path(__file__).resolve().parent
    source = Path(sys.argv[1]) if len(sys.argv) > 1 else project.parent.parent / "project_superdex"
    assets = (source / "assets").resolve()
    if not assets.is_dir():
        sys.exit(f"There's no Project SuperDex at '{source}'. Pass its path as an argument.")

    found = set()
    pending = [assets / file for file in FILES]
    while pending:
        path = pending.pop()
        if path in found:
            continue
        if not path.is_file():
            sys.exit(f"'{path}' doesn't exist. These examples may need another version of Project SuperDex.")
        found.add(path)
        root = find_root(path, assets)
        if (root / ".superdex_root").exists():
            found.add(root / ".superdex_root")
        if path.suffix in (".glb", ".h5"):
            continue
        for text in get_strings(json.loads(path.read_text(encoding="utf-8"))):
            if "." not in text or "\n" in text or len(text) > 300:
                continue
            # The same places in which SuperDex looks for files.
            folders = [path.parent, root]
            if text.startswith("//"):
                folders = [root]
            elif text.startswith("@"):
                folders = [assets]
            for folder in folders:
                other = (folder / text.lstrip("/@")).resolve()
                if other.is_file() and assets in other.parents:
                    pending.append(other)
                    break

    for path in list(found):
        for folder in path.parents:
            if folder == assets:
                break
            found.update(file for file in folder.iterdir() if file.is_file() and file.name.startswith(LEGAL))

    copied = 0
    for path in sorted(found):
        target = project / "assets" / path.relative_to(assets)
        if target.exists() and target.stat().st_size == path.stat().st_size and target.stat().st_mtime == path.stat().st_mtime:
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, target)
        copied += 1
    size = sum(path.stat().st_size for path in found) / 1e6
    print(f"{len(found)} files ({size:.0f} MB) are in '{project / 'assets'}', {copied} of them are new.")


if __name__ == "__main__":
    main()
