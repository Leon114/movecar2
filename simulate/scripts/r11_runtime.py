"""Load the R11 full-car + CUMT arena MuJoCo model safely on non-ASCII Windows paths."""

import json
from pathlib import Path

import mujoco

SIMULATE = Path(__file__).resolve().parents[1]
ASSETS_DIR = SIMULATE / "assets"
OUTPUTS_DIR = SIMULATE / "outputs"


def load_r11_arena(assets_dir: Path = ASSETS_DIR) -> mujoco.MjModel:
    files = (
        "arena_elements.xml",
        "r11_robot.xml",
        "textures/arena_floor.png",
        "textures/task_board.png",
        "meshes/workpiece_visual.stl",
        "meshes/workpiece_frustum_bot.stl",
        "meshes/workpiece_frustum_top.stl",
        "meshes/r11_mj/link0_base.stl",
        "meshes/r11_mj/link1_yaw.stl",
        "meshes/r11_mj/link2_z.stl",
        "meshes/r11_mj/link3_r.stl",
        "meshes/r11_mj/link4_finger_left.stl",
        "meshes/r11_mj/link5_finger_right.stl",
    )
    assets = {name: (assets_dir / name).read_bytes() for name in files}
    scene = (assets_dir / "r11_arena_world.xml").read_text(encoding="utf-8")
    return mujoco.MjModel.from_xml_string(scene, assets)


def load_r11_meta() -> dict:
    return json.loads((OUTPUTS_DIR / "r11_mujoco_meta.json").read_text(encoding="utf-8"))
