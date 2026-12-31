import json
import os


def can_build(env, platform):
    env.module_add_dependencies("superdex_robotics", ["superdex_physics"])
    if env["disable_physics_3d"]:
        return False
    # The physics module prints how to build the libraries if they are missing.
    info_path = os.path.join("bin", "build_deps", "superdex", env["precision"], "build_info.json")
    return platform == "macos" and env["arch"] == "arm64" and os.path.isfile(info_path)


def configure(env):
    info_path = os.path.join("bin", "build_deps", "superdex", env["precision"], "build_info.json")
    with open(info_path, encoding="utf-8") as f:
        env["superdex_robotics_libraries"] = json.load(f)["robotics_libraries"]


def get_doc_classes():
    return [
        "ResourceImporterSuperdexBot",
        "ResourceImporterSuperdexController",
        "ResourceImporterSuperdexScene",
        "SuperdexBot",
        "SuperdexBot3D",
        "SuperdexBotController",
        "SuperdexBotIK3D",
        "SuperdexBotSensor",
        "SuperdexIKGoal3D",
    ]


def get_doc_path():
    return "doc_classes"
