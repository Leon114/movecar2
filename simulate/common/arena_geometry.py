"""Shared arena configuration and coordinate calculations in SI units."""

from math import cos, pi, radians, sin
from pathlib import Path
from random import Random

import yaml


ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "common" / "arena_config.yaml"
ZONES = ("rough_processing", "temporary_storage")


def load_config(path: Path = CONFIG_PATH) -> dict:
    with path.open(encoding="utf-8-sig") as stream:
        config = yaml.safe_load(stream)
    placement = config["placement"]
    if placement["mode"] not in {"midpoint", "random"} or type(placement["seed"]) is not int:
        raise ValueError("Placement requires midpoint or random mode and an integer seed")
    rng = Random(placement["seed"])

    def sample(bounds):
        low, high = bounds
        if low > high:
            raise ValueError(f"Placement bounds are reversed: {bounds}")
        return rng.uniform(low, high) if placement["mode"] == "random" else (low + high) / 2

    board = config["task_board"]
    board["center"] = (board["x"], sample(board["y_range"]))
    disc, piece = config["material_area"], config["workpieces"]
    radius = disc["diameter"] / 2
    disc["center"] = (sample(disc["x_range"]), config["arena"]["size"][1] / 2 + radius - disc["intrusion"])
    if config["active_start_zone"] not in (1, 2) or set(config["start_zones"]["centers"]) != {1, 2}:
        raise ValueError("active_start_zone must select start zone 1 or 2")
    if not (6 <= disc["period"] <= 10 and 0.08 <= disc["height"] <= 0.10
            and 0.075 <= disc["intrusion"] <= 0.085 and 0.04 <= piece["mass"] <= 0.10):
        raise ValueError("Turntable period, height, intrusion or workpiece mass is outside the competition range")
    if (disc["direction"] not in {"cw", "ccw"} or not 0 <= disc["stop_error_deg"] < 60
            or not 0 < disc["ramp_time"] <= disc["period"]/6 * (1 - disc["stop_error_deg"]/60)
            or disc["dwell"] <= 0):
        raise ValueError("Invalid turntable direction, dwell, ramp time or stop error")
    if disc["station_radius"] + piece["rim_radius"] >= radius:
        raise ValueError("Workpiece bases must fit inside the turntable")
    if disc["base_radius"] > radius or disc["height"] <= disc["disc_thickness"] + disc["base_clearance"]:
        raise ValueError("Turntable support does not fit beneath the disc")
    z = piece["section_z"]
    sphere_r, sphere_z = piece["sphere_radius"], piece["sphere_center_z"]
    if (len(z) != 6 or z[0] != 0 or any(b <= a for a, b in zip(z, z[1:]))
            or not all(abs(sphere_r**2 - (height-sphere_z)**2 - piece["neck_radius"]**2) < 1e-10
                       for height in (z[2], z[3]))):
        raise ValueError("Workpiece section profile must meet the sphere at both necks")
    scoring = config["scoring"]
    diameters = scoring["ring_outer_diameters"]
    if (len(diameters) != 6 or len(scoring["ring_scores"]) != 6 or diameters[0] < 2 * piece["rim_radius"]
            or any(b <= a for a, b in zip(diameters, diameters[1:])) or not 0 < scoring["fallen_angle_deg"] <= 180):
        raise ValueError("Use six increasing scoring diameters that contain the workpiece base")
    for zone in ZONES:
        section = config[zone]
        if set(section["target_centers"]) != {1, 2, 3}:
            raise ValueError(f"{zone} requires target numbers 1, 2 and 3")
        for center in section["target_centers"].values():
            if any(abs(c - origin) + diameters[-1] / 2 > size / 2
                   for c, origin, size in zip(center, section["center"], section["size"])):
                raise ValueError(f"Scoring ring extends beyond its white board in {zone}")
    return config


def station_offset(config: dict, index: int, angle: float = 0.0) -> tuple[float, float]:
    disc = config["material_area"]
    azimuth = radians(disc["first_station_deg"]) + index * (2 * pi / 3) + angle
    radius = disc["station_radius"]
    return radius * cos(azimuth), radius * sin(azimuth)


def piece_name(batch: int, color_id: int) -> str:
    return f"arena_piece_{batch}_{color_id}"


def target_name(zone: str, number: int) -> str:
    prefix = "rough" if zone == "rough_processing" else "temp"
    return f"arena_{prefix}_{number}"
