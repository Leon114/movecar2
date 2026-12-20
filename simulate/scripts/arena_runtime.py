"""Load the generated arena and launch its competition control loop."""

from pathlib import Path

import mujoco

from generate_arena import ASSETS_DIR, load_config
from sim.arena_rules import TurntableController


def load_arena(assets_dir: Path = ASSETS_DIR) -> mujoco.MjModel:
    """Load the standalone scene even when Windows paths contain non-ASCII characters."""
    files = ("arena_elements.xml", "textures/arena_floor.png", "textures/task_board.png",
             "meshes/workpiece_visual.stl", "meshes/workpiece_frustum_bot.stl", "meshes/workpiece_frustum_top.stl")
    assets = {name: (assets_dir / name).read_bytes() for name in files}
    scene = (assets_dir / "arena_world.xml").read_text(encoding="utf-8")
    return mujoco.MjModel.from_xml_string(scene, assets)


def reset_arena_round(model: mujoco.MjModel, data: mujoco.MjData, config: dict | None = None) -> TurntableController:
    """Start a new round and return the controller to call before each physics step."""
    return TurntableController(model, data, config if config is not None else load_config())
