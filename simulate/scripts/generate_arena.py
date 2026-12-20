"""Generate a 1:1 CUMT arena, its printed surfaces and rotational workpiece meshes."""

from math import ceil, floor, pi, sqrt
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from common.arena_geometry import CONFIG_PATH, ROOT, ZONES, load_config, piece_name, station_offset, target_name
from sim.arena_rules import parse_task_code

ASSETS_DIR = ROOT / "assets"


def vector(values) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def font(size: int):
    for path in ("C:/Windows/Fonts/arialbd.ttf", "DejaVuSans-Bold.ttf"):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def draw_floor(config: dict, path: Path) -> None:
    lx, ly = config["arena"]["size"]
    palette = config["texture"]
    density = palette["pixels_per_meter"]
    width, height = round(lx * density), round(ly * density)
    sx, sy = width / lx, height / ly
    image = Image.new("RGB", (width, height), tuple(palette["background_rgb"]))
    draw = ImageDraw.Draw(image)

    def edges(x: float, y: float) -> tuple[float, float]:
        return (x + lx / 2) * sx, (ly / 2 - y) * sy

    def rectangle(center, size, color) -> None:
        x, y = center
        dx, dy = (value / 2 for value in size)
        left, top = edges(x - dx, y + dy)
        right, bottom = edges(x + dx, y - dy)
        draw.rectangle((round(left), round(top), round(right) - 1, round(bottom) - 1), fill=tuple(color))

    layout = config["layout"]
    outer, cross = layout["outer_lane_width"], layout["cross_lane_width"]
    for sign in (-1, 1):
        rectangle((sign * (lx - outer) / 2, 0), (outer, ly), palette["lane_rgb"])
        rectangle((0, sign * (ly - outer) / 2), (lx, outer), palette["lane_rgb"])
    rectangle((0, 0), (lx, cross), palette["lane_rgb"])
    rectangle((0, 0), (cross, ly), palette["lane_rgb"])
    for center in layout["forbidden_centers"]:
        rectangle(center, layout["forbidden_size"], palette["forbidden_rgb"])
    for center in config["start_zones"]["centers"].values():
        rectangle(center, config["start_zones"]["size"], palette["start_rgb"])

    white = tuple(palette["target_board_rgb"])
    ink = tuple(palette["ring_rgb"])
    radii = [diameter / 2 for diameter in config["scoring"]["ring_outer_diameters"]]
    for zone in ZONES:
        section = config[zone]
        rectangle(section["center"], section["size"], white)
        for number, center in section["target_centers"].items():
            u, v = edges(*center)
            left, top = floor(u - radii[-1] * sx - 2), floor(v - radii[-1] * sy - 2)
            right, bottom = ceil(u + radii[-1] * sx + 2), ceil(v + radii[-1] * sy + 2)
            # Sample at subpixel centers. The top texture edge represents world +Y.
            samples = 8
            y, x = np.ogrid[:(bottom-top)*samples, :(right-left)*samples]
            r2 = ((left + (x+.5)/samples - u)/sx)**2 + ((top + (y+.5)/samples - v)/sy)**2
            mask = np.zeros_like(r2, dtype=bool)
            for radius in radii:
                mask |= (r2 <= radius**2) & (r2 >= (radius - palette["ring_line_width"])**2)
            patch = Image.new("RGB", (mask.shape[1], mask.shape[0]), white)
            patch.paste(ink, (0, 0, patch.width, patch.height), Image.fromarray(mask.astype(np.uint8)*255))
            ImageDraw.Draw(patch).text(((u-left)*samples, (v-top)*samples), str(number),
                                        font=font(round(palette["target_number_height"]*sy*samples)),
                                        fill=ink, anchor="mm")
            image.paste(patch.resize((right-left, bottom-top), Image.Resampling.BOX), (left, top))
    image.save(path)


def draw_task_board(config: dict, path: Path) -> None:
    board = config["task_board"]
    qr = cv2.QRCodeEncoder_create().encode(board["code"])
    qr = np.pad(qr, 4, constant_values=255)
    module = config["texture"]["qr_pixels_per_module"]
    qr = Image.fromarray(qr).resize((qr.shape[1]*module, qr.shape[0]*module), Image.Resampling.NEAREST)
    height = qr.height + 57
    width = round(height * board["size"][0] / board["size"][1])
    if width < qr.width + 6:
        raise ValueError("Task-board proportions must leave room for the QR code")
    image = Image.new("RGB", (width, height), "white")
    image.paste(qr, ((width - qr.width) // 2, 0))
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, width - 1, height - 1), outline="#111111", width=3)
    draw.text((width / 2, qr.height + 22), board["code"], font=font(43), fill="#111111", anchor="mm")
    image.save(path)


def write_revolution(path: Path, profile, slices: int) -> None:
    """Write a closed, outward-wound binary STL for a profile ordered by height."""
    angles = np.arange(slices) * (2*pi/slices)
    rings = [np.column_stack((radius*np.cos(angles), radius*np.sin(angles), np.full(slices, z)))
             for z, radius in profile]
    bottom = np.array((0, 0, profile[0][0]))
    top = np.array((0, 0, profile[-1][0]))

    def write_triangle(stream, a, b, c):
        normal = np.cross(b - a, c - a)
        normal /= np.linalg.norm(normal)
        stream.write(struct.pack("<12fH", *normal, *a, *b, *c, 0))

    with path.open("wb") as stream:
        stream.write(b"CUMT arena workpiece".ljust(80, b" "))
        stream.write(struct.pack("<I", 2 * slices * len(rings)))
        for i in range(slices):
            j = (i + 1) % slices
            write_triangle(stream, bottom, rings[0][j], rings[0][i])
            for low, high in zip(rings, rings[1:]):
                write_triangle(stream, low[i], low[j], high[j])
                write_triangle(stream, low[i], high[j], high[i])
            write_triangle(stream, top, rings[-1][i], rings[-1][j])


def draw_workpiece_meshes(config: dict, meshes: Path) -> None:
    piece = config["workpieces"]
    z0, z1, z2, z3, z4, z5 = piece["section_z"]
    rim, neck = piece["rim_radius"], piece["neck_radius"]
    sphere_z, sphere_r = piece["sphere_center_z"], piece["sphere_radius"]
    sphere_heights = np.linspace(z2, z3, piece["sphere_segments"] + 1)
    sphere = [(z, sqrt(sphere_r**2 - (z - sphere_z)**2)) for z in sphere_heights]
    profile = [(z0, rim), (z1, rim), *sphere, (z4, rim), (z5, rim)]
    for name, points in (("visual", profile), ("frustum_bot", [(z1, rim), (z2, neck)]),
                         ("frustum_top", [(z3, neck), (z4, rim)])):
        write_revolution(meshes / f"workpiece_{name}.stl", points, piece["mesh_slices"])


def box(world, name, position, size, **attributes):
    return ET.SubElement(world, "geom", type="box", name=name, pos=vector(position),
                         size=vector(size), **attributes)


def site(world, name, position):
    ET.SubElement(world, "site", name=name, pos=vector(position), rgba="0 0 0 0", size="0.002")


def add_camera(world, name, look_at, offset, fovy, **attributes):
    offset = np.asarray(offset)
    local_z = offset / np.linalg.norm(offset)
    local_x = np.cross((0, 0, 1), local_z)
    local_x /= np.linalg.norm(local_x)
    local_y = np.cross(local_z, local_x)
    ET.SubElement(world, "camera", name=name, pos=vector(np.asarray(look_at) + offset),
                  xyaxes=vector((*local_x, *local_y)), fovy=str(fovy), **attributes)


def add_boundaries(world, config):
    arena, disc = config["arena"], config["material_area"]
    hx, hy = (value / 2 for value in arena["size"])
    wall_h, wall_t = arena["fence_height"] / 2, arena["fence_thickness"] / 2
    thickness = 2 * wall_t
    material = {"rgba": vector(arena["fence_rgba"]), "class": "arena_contact"}
    box(world, "arena_fence_south", (0, -hy - wall_t, wall_h), (hx + thickness, wall_t, wall_h), **material)
    for label, sign in (("east", 1), ("west", -1)):
        box(world, f"arena_fence_{label}", (sign * (hx + wall_t), 0, wall_h), (wall_t, hy, wall_h), **material)

    cx, cy = disc["center"]
    # Clear the entire disc for every Y in the fence strip, including its outer face.
    closest_y = min(max(cy, hy), hy + thickness)
    radius = disc["diameter"] / 2
    half_notch = sqrt(radius**2 - (closest_y - cy)**2) + arena["fence_notch_clearance"]
    end = hx + thickness
    for label, left, right in (("west", -end, cx-half_notch), ("east", cx+half_notch, end)):
        box(world, f"arena_fence_north_{label}", ((left+right)/2, hy+wall_t, wall_h),
            ((right-left)/2, wall_t, wall_h), **material)


def add_workpiece(world, config, batch, color_id, position):
    piece = config["workpieces"]
    name = piece_name(batch, color_id)
    body = ET.SubElement(world, "body", name=name, pos=vector(position))
    ET.SubElement(body, "freejoint", name=f"{name}_joint", align="false")
    rgb = [channel/255 for channel in piece["colors"][color_id]]
    ET.SubElement(body, "geom", name=f"{name}_visual", type="mesh", mesh="arena_workpiece_visual",
                  rgba=vector((*rgb, 1)), contype="0", conaffinity="0", mass=str(piece["mass"]))
    z0, z1, _, _, z4, z5 = piece["section_z"]
    attributes = {"class": "arena_contact", "group": "3", "mass": "0",
                  "friction": vector(piece["friction"]), "rgba": "0 0 0 0"}
    for tag, low, high in (("bottom", z0, z1), ("top", z4, z5)):
        ET.SubElement(body, "geom", name=f"{name}_{tag}", type="cylinder",
                      size=vector((piece["rim_radius"], (high-low)/2)), pos=vector((0, 0, (low+high)/2)),
                      **attributes)
    for tag in ("frustum_bot", "frustum_top"):
        ET.SubElement(body, "geom", name=f"{name}_{tag}", type="mesh", mesh=f"arena_workpiece_{tag}", **attributes)
    ET.SubElement(body, "geom", name=f"{name}_sphere", type="sphere", size=str(piece["sphere_radius"]),
                  pos=vector((0, 0, piece["sphere_center_z"])), **attributes)


def add_turntable(world, config, task):
    disc, piece = config["material_area"], config["workpieces"]
    cx, cy = disc["center"]
    disc_half = disc["disc_thickness"] / 2
    base_half = (disc["height"] - disc["disc_thickness"] - disc["base_clearance"]) / 2
    ET.SubElement(world, "geom", name="arena_turntable_base", type="cylinder", rgba="0.20 0.23 0.26 1",
                  pos=vector((cx, cy, base_half)), size=vector((disc["base_radius"], base_half)),
                  **{"class": "arena_contact"})
    table = ET.SubElement(world, "body", name="arena_turntable", pos=vector((cx, cy, disc["height"]-disc_half)))
    ET.SubElement(table, "joint", name="arena_turntable_hinge", type="hinge", axis="0 0 1",
                  damping=str(disc["joint_damping"]), limited="false")
    ET.SubElement(table, "geom", name="arena_turntable_disc", type="cylinder", rgba="0.48 0.53 0.58 1",
                  size=vector((disc["diameter"]/2, disc_half)), mass=str(disc["disc_mass"]),
                  friction=vector(disc["friction"]), **{"class": "arena_contact"})
    site(table, "arena_turntable_center", (0, 0, disc_half))

    rx, ry = piece["reserve_center"]
    rw, rd, rh = piece["reserve_size"]
    box(world, "arena_reserve_rack", (rx, ry, rh/2), (rw/2, rd/2, rh/2),
        rgba="0.29 0.33 0.38 1", **{"class": "arena_contact"})
    clearance = piece["spawn_clearance"]
    for index, job in enumerate(task.first_batch):
        dx, dy = station_offset(config, index)
        site(table, f"arena_station_{index + 1}", (dx, dy, disc_half))
        add_workpiece(world, config, 1, job.color_id, (cx+dx, cy+dy, disc["height"]+clearance))
    for index, job in enumerate(task.second_batch):
        add_workpiece(world, config, 2, job.color_id, (rx+(index-1)*piece["reserve_spacing"], ry, rh+clearance))


def build_mjcf(config: dict):
    arena, physics, render = (config[key] for key in ("arena", "physics", "render"))
    disc, board = config["material_area"], config["task_board"]
    hx, hy = (value / 2 for value in arena["size"])
    floor_h = arena["floor_thickness"] / 2
    task = parse_task_code(board["code"])

    scene = ET.Element("mujoco", model="CUMT Logistics Qualifying Arena")
    scene.append(ET.Comment("Generated from common/arena_config.yaml."))
    option = ET.SubElement(scene, "option", timestep=str(physics["timestep"]), gravity=vector(physics["gravity"]),
                           integrator="implicitfast", iterations=str(physics["iterations"]), cone="elliptic")
    ET.SubElement(option, "flag", multiccd="enable")
    visual = ET.SubElement(scene, "visual")
    sizes = (render["top_size"], render["close_size"])
    ET.SubElement(visual, "global", offwidth=str(max(size[0] for size in sizes)),
                  offheight=str(max(size[1] for size in sizes)), azimuth="-40", elevation="-48")
    ET.SubElement(visual, "quality", numslices="64", offsamples="4")
    ET.SubElement(visual, "headlight", active="0")
    ET.SubElement(scene, "include", file="arena_elements.xml")

    module = ET.Element("mujocoinclude")
    assets = ET.SubElement(module, "asset")
    for name, file in (("floor", "arena_floor.png"), ("board", "task_board.png")):
        ET.SubElement(assets, "texture", name=f"arena_{name}_texture", type="2d", file=f"textures/{file}")
        ET.SubElement(assets, "material", name=f"arena_{name}_material", texture=f"arena_{name}_texture",
                      texuniform="false", texrepeat="1 1", emission="0.22", specular="0", shininess="0")
    for name in ("visual", "frustum_bot", "frustum_top"):
        attributes = {"smoothnormal": "true", "inertia": "exact"} if name == "visual" else {}
        ET.SubElement(assets, "mesh", name=f"arena_workpiece_{name}", file=f"meshes/workpiece_{name}.stl", **attributes)

    contact = ET.SubElement(ET.SubElement(module, "default"), "default", {"class": "arena_contact"})
    ET.SubElement(contact, "geom", condim=str(physics["condim"]), solref=vector(physics["solref"]),
                  solimp=vector(physics["solimp"]))
    world = ET.SubElement(module, "worldbody")
    ET.SubElement(world, "light", name="arena_key", type="directional", pos="-1 -2 4", dir="0.35 0.25 -1",
                  diffuse="0.52 0.52 0.52", ambient="0.25 0.25 0.25", castshadow="false")
    ET.SubElement(world, "light", name="arena_fill", type="directional", pos="2 1 3", dir="-0.6 -0.48 -0.55",
                  diffuse="0.23 0.23 0.23", ambient="0.12 0.12 0.12", castshadow="false")
    box(world, "arena_floor", (0, 0, -floor_h), (hx, hy, floor_h), material="arena_floor_material",
        friction=vector(arena["floor_friction"]), **{"class": "arena_contact"})
    add_boundaries(world, config)

    bx, by = board["center"]
    bw, bh = board["size"]
    box(world, "arena_task_board", (bx, by, board["bottom_z"]+bh/2), (bw/2, bh/2, board["thickness"]/2),
        xyaxes="0 -1 0 0 0 1", material="arena_board_material")
    post_x = bx + arena["fence_thickness"] + 0.009
    box(world, "arena_task_board_mount", (post_x, by, board["bottom_z"]/2), (0.009, bw/4, board["bottom_z"]/2),
        rgba="0.24 0.28 0.33 1")
    box(world, "arena_task_board_brace", ((bx+post_x)/2, by, board["bottom_z"]+0.002),
        ((post_x-bx)/2, bw/4, 0.004), rgba="0.24 0.28 0.33 1")
    add_turntable(world, config, task)

    site(world, "arena_origin", (0, 0, 0))
    site(world, "arena_tower_mount", arena["tower_mount"])
    for number, center in config["start_zones"]["centers"].items():
        site(world, f"arena_start_{number}", (*center, 0))
    center = config["start_zones"]["centers"][config["active_start_zone"]]
    site(world, "arena_robot_spawn", (*center, 0))
    for zone in ZONES:
        for number, center in config[zone]["target_centers"].items():
            site(world, target_name(zone, number), (*center, 0))

    cx, cy = disc["center"]
    north = max(hy + arena["fence_thickness"], cy + disc["diameter"] / 2)
    south = -hy - arena["fence_thickness"]
    top_width, top_height = render["top_size"]
    margin = render["top_margin"]
    span = max((2*(hx+arena["fence_thickness"]+margin))*top_height/top_width, north-south+2*margin)
    ET.SubElement(world, "camera", name="cam_top", projection="orthographic", fovy=str(span),
                  pos=vector((0, (north+south)/2, 3.4)), xyaxes="1 0 0 0 1 0")
    add_camera(world, "cam_iso", (0, 0.03, -0.12), (-2.65, -2.9, 3.35), 45)
    add_camera(world, "cam_turntable", (cx, cy-0.005, disc["height"]+0.04), (0.24, -0.43, 0.245), 46)
    add_camera(world, "cam_rough", (*config["rough_processing"]["center"], 0.05), (0.10, 0.47, 0.29), 50)
    add_camera(world, "cam_temp", (*config["temporary_storage"]["center"], 0.06), (0.46, -0.13, 0.31), 50)
    sx, sy = station_offset(config, 0)
    add_camera(world, "cam_workpiece", (cx+sx, cy+sy, disc["height"]+0.035), (0.09, -0.19, 0.10), 31,
               mode="targetbodycom", target=piece_name(1, task.first_batch[0].color_id))

    actuators = ET.SubElement(module, "actuator")
    ET.SubElement(actuators, "position", name="arena_turntable_drive", joint="arena_turntable_hinge",
                  kp=str(disc["position_gain"]), kv=str(disc["velocity_gain"]))
    return scene, module


def generate_arena(config_path: Path = CONFIG_PATH, assets_dir: Path = ASSETS_DIR) -> dict:
    config = load_config(config_path)
    parse_task_code(config["task_board"]["code"])
    textures, meshes = assets_dir / "textures", assets_dir / "meshes"
    textures.mkdir(parents=True, exist_ok=True)
    meshes.mkdir(parents=True, exist_ok=True)
    draw_floor(config, textures / "arena_floor.png")
    draw_task_board(config, textures / "task_board.png")
    draw_workpiece_meshes(config, meshes)
    scene, module = build_mjcf(config)
    legacy = ET.Element("mujoco")
    ET.SubElement(legacy, "include", file="arena_world.xml")
    for tree, filename in ((scene, "arena_world.xml"), (module, "arena_elements.xml"), (legacy, "arena.xml")):
        ET.indent(tree, space="  ")
        ET.ElementTree(tree).write(assets_dir / filename, encoding="utf-8", xml_declaration=True)
    return config


if __name__ == "__main__":
    generate_arena()
    print("Generated arena_world.xml, arena_elements.xml, two textures and three workpiece meshes.")
