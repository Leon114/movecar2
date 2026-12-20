"""Simulated turntable movement and adjudication for the CUMT qualifying round."""

from dataclasses import dataclass
from math import acos, cos, degrees, dist, isfinite, pi, radians, sin, sqrt
from random import Random

import mujoco
from common.arena_geometry import piece_name, station_offset


COLOR_NAMES = {1: "red", 2: "blue", 3: "green"}


@dataclass(frozen=True)
class Placement:
    color_id: int
    color: str
    rough_target: int
    storage_target: int
    storage_level: int


@dataclass(frozen=True)
class Task:
    first_batch: tuple[Placement, ...]
    second_batch: tuple[Placement, ...]


def parse_task_code(code: str) -> Task:
    """Resolve the pickup order and both destinations for each batch."""
    groups = code.split("+")
    if len(groups) != 4 or any(sorted(group) != ["1", "2", "3"] for group in groups):
        raise ValueError("Task code needs four permutations of 123 joined by '+'")
    first_colors, first_targets, second_colors, second_targets = [tuple(map(int, group)) for group in groups]
    indices = dict(zip(first_colors, first_targets))
    batch1 = tuple(Placement(color, COLOR_NAMES[color], index, index, 1)
                   for color, index in zip(first_colors, first_targets))
    batch2 = tuple(Placement(color, COLOR_NAMES[color], index, indices[color], 2)
                   for color, index in zip(second_colors, second_targets))
    return Task(batch1, batch2)


@dataclass(frozen=True)
class RingResult:
    zone: str
    target: int
    offset: float
    ring: int
    points: int
    tilt_deg: float
    fallen: bool


class ArenaReferee:
    def __init__(self, config: dict):
        self.centers = {zone: config[zone]["target_centers"]
                        for zone in ("rough_processing", "temporary_storage")}
        scoring = config["scoring"]
        base_radius = config["workpieces"]["rim_radius"]
        self.thresholds = [diameter / 2 - base_radius for diameter in scoring["ring_outer_diameters"]]
        self.points = scoring["ring_scores"]
        self.fallen_angle = scoring["fallen_angle_deg"]

    def score(self, center_xy, zone: str, target: int, body_z=(0, 0, 1)) -> RingResult:
        """Score a base center against the selected target and test its local Z-axis."""
        if zone not in self.centers or target not in self.centers[zone]:
            raise ValueError(f"Unknown arena target: {zone}/{target}")
        offset = dist(center_xy, self.centers[zone][target])
        length = sqrt(sum(component**2 for component in body_z))
        if not isfinite(offset) or not isfinite(length) or length == 0:
            raise ValueError("Expected a finite base center and a nonzero body Z-axis")
        tilt = degrees(acos(max(-1.0, min(1.0, body_z[2] / length))))
        fallen = tilt >= self.fallen_angle
        if not fallen:
            for index, (threshold, points) in enumerate(zip(self.thresholds, self.points), 1):
                if offset <= threshold + 1e-12:
                    return RingResult(zone, target, offset, index, points, tilt, False)
        return RingResult(zone, target, offset, 0, 0, tilt, fallen)

    @staticmethod
    def valid_storage_stack(upper: Placement, lower: Placement, lower_result: RingResult,
                            *, stable_contact: bool) -> bool:
        """The second batch stacks on its correctly placed same-color first-batch piece."""
        return (stable_contact and upper.storage_level == 2 and lower.storage_level == 1
                and upper.color_id == lower.color_id and upper.storage_target == lower.storage_target
                and lower_result.zone == "temporary_storage" and lower_result.target == lower.storage_target
                and lower_result.points > 0)


class TurntableController:
    """Track a ramped position command and dwell at each 120-degree station."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, config: dict):
        self.model, self.data, self.config = model, data, config
        self.disc = config["material_area"]
        self.piece = config["workpieces"]
        self.task = parse_task_code(config["task_board"]["code"])
        self.joint = data.joint("arena_turntable_hinge")
        self.drive_id = model.actuator("arena_turntable_drive").id
        self.direction = 1 if self.disc["direction"] == "ccw" else -1
        self.speed = 2 * pi / self.disc["period"]
        self.reset()

    def reset(self) -> None:
        """Reset the full scene and rearm the first batch."""
        mujoco.mj_resetData(self.model, self.data)
        self.rng = Random(self.config["placement"]["seed"])
        self.started_at = self.data.time
        self.phase = "turn"
        self.completed_cycles = 0
        self.second_batch_loaded = False
        self.origin = self.joint.qpos.item()
        self._begin_turn(self.origin)
        self.data.ctrl[self.drive_id] = self.origin
        mujoco.mj_forward(self.model, self.data)

    def _begin_turn(self, start: float) -> None:
        error = radians(self.disc["stop_error_deg"])
        self.start_angle = start
        self.goal_angle = self.origin + self.direction * (self.completed_cycles + 1) * (2*pi/3)
        self.goal_angle += self.rng.uniform(-error, error)
        # The two smooth ramps together cover the same distance as one full-speed ramp span.
        self.travel_duration = abs(self.goal_angle - start) / self.speed + self.disc["ramp_time"]

    def _ramp(self, time: float) -> tuple[float, float]:
        ramp = self.disc["ramp_time"]
        fraction = time / ramp
        return (self.speed * ramp * fraction**3 * (1 - fraction/2),
                self.speed * fraction**2 * (3 - 2*fraction))

    def update(self) -> None:
        """Set the drive command for the current simulation time before calling mj_step."""
        elapsed = self.data.time - self.started_at
        dwell = self.disc["dwell"]
        while elapsed >= self.travel_duration + dwell:
            self.started_at += self.travel_duration + dwell
            self.completed_cycles += 1
            self._begin_turn(self.goal_angle)
            elapsed = self.data.time - self.started_at

        if elapsed >= self.travel_duration:
            self.phase = "dwell"
            self.data.ctrl[self.drive_id] = self.goal_angle
            return

        self.phase = "turn"
        ramp = self.disc["ramp_time"]
        remaining = self.travel_duration - elapsed
        if elapsed < ramp:
            displacement, velocity = self._ramp(elapsed)
        elif remaining < ramp:
            last_displacement, velocity = self._ramp(remaining)
            displacement = abs(self.goal_angle - self.start_angle) - last_displacement
        else:
            displacement = self.speed * (elapsed - ramp / 2)
            velocity = self.speed
        feedforward = (self.disc["velocity_gain"] + self.disc["joint_damping"]) / self.disc["position_gain"]
        self.data.ctrl[self.drive_id] = self.start_angle + self.direction * (displacement + feedforward * velocity)

    def refresh_second_batch(self) -> bool:
        """Move the reserved pieces onto a stationary disc once the first batch has left it."""
        if self.second_batch_loaded or self.phase != "dwell" or abs(self.joint.qvel.item()) > 0.02:
            return False
        mujoco.mj_forward(self.model, self.data)
        cx, cy = self.disc["center"]
        radius = self.disc["diameter"] / 2 + self.piece["rim_radius"]
        for job in self.task.first_batch:
            if dist(self.data.body(piece_name(1, job.color_id)).xpos[:2], (cx, cy)) <= radius:
                return False
        angle = self.joint.qpos.item()
        z = self.disc["height"] + self.piece["spawn_clearance"]
        for index, job in enumerate(self.task.second_batch):
            dx, dy = station_offset(self.config, index, angle)
            joint = self.data.joint(f"{piece_name(2, job.color_id)}_joint")
            joint.qpos[:] = (cx + dx, cy + dy, z, cos(angle/2), 0, 0, sin(angle/2))
            joint.qvel[:] = 0
        self.second_batch_loaded = True
        mujoco.mj_forward(self.model, self.data)
        return True
