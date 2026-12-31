import json
import os

from methods import print_warning


def get_stage_dir(env):
    # Written by `build_superdex.py`.
    return os.path.join("bin", "build_deps", "superdex", env["precision"])


def can_build(env, platform):
    env.module_add_dependencies("superdex_physics", ["jolt_physics"])
    if env["disable_physics_3d"]:
        return False
    if platform != "macos" or env["arch"] != "arm64":
        return False

    info_path = os.path.join(get_stage_dir(env), "build_info.json")
    if not os.path.isfile(info_path):
        print_warning(
            "Superdex physics requires native libraries that were not found.\n"
            "Build them by running `python3 modules/superdex_physics/build_superdex.py --precision {}`.\n"
            "Alternatively, disable it by compiling with `module_superdex_physics_enabled=no` explicitly.".format(
                env["precision"]
            )
        )
        return False
    return True


def configure(env):
    with open(os.path.join(get_stage_dir(env), "build_info.json"), encoding="utf-8") as f:
        env["superdex_libraries"] = json.load(f)["libraries"]


def get_doc_classes():
    return [
        "ResourceImporterSuperdexModel",
        "ResourceImporterSuperdexPrefab",
        "SuperdexActor3D",
        "SuperdexActorGroup3D",
        "SuperdexArticulation3D",
        "SuperdexAttachment3D",
        "SuperdexDebugger3D",
        "SuperdexDeformable3D",
        "SuperdexDeformableBody3D",
        "SuperdexModel",
        "SuperdexPrefab",
        "SuperdexPrefab3D",
        "SuperdexRod3D",
        "SuperdexSDFShape3D",
        "SuperdexShell3D",
        "SuperdexSkin3D",
        "SuperdexSoft3D",
    ]


def get_doc_path():
    return "doc_classes"
