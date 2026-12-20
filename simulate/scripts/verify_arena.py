"""Generate the competition arena, check its geometry and rules, and render acceptance images."""

from copy import deepcopy
from math import ceil, degrees, dist, radians

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw

from generate_arena import ASSETS_DIR, ROOT, ZONES, font, generate_arena, piece_name, target_name
from arena_runtime import load_arena
from sim.arena_rules import ArenaReferee, TurntableController, parse_task_code

OUTPUTS = ROOT / "outputs"
ROUGH, TEMP = ZONES


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_state(data):
    check(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(), "Nonfinite simulation state")
    check(not any(warning.number for warning in data.warning), "MuJoCo reported a runtime warning")


def contact_pairs(data, margin=0.0004):
    return {frozenset(contact.geom) for contact in data.contact if contact.dist <= margin}


def verify_geometry(model, data, config):
    arena, disc, piece = (config[key] for key in ("arena", "material_area", "workpieces"))
    board = data.geom("arena_task_board")
    np.testing.assert_allclose(board.xpos[:2], config["task_board"]["center"], atol=1e-10)
    np.testing.assert_allclose(board.xmat.reshape(3, 3)[:, 2], (-1, 0, 0), atol=1e-10)
    for number in range(1, 4):
        station = data.site(f"arena_station_{number}").xpos
        check(abs(dist(station[:2], disc["center"]) - disc["station_radius"]) < 1e-10, "Bad station radius")
    for name in ("arena_fence_north_west", "arena_fence_north_east"):
        wall = model.geom(name)
        closest = np.clip(disc["center"], wall.pos[:2] - wall.size[:2], wall.pos[:2] + wall.size[:2])
        check(dist(closest, disc["center"]) > disc["diameter"] / 2, "Turntable intersects north fence")
        check(abs(wall.size[2]*2 - arena["fence_height"]) < 1e-10, "Fence height is incorrect")
    geometry = mujoco.mjtGeom
    parts = {"bottom": geometry.mjGEOM_CYLINDER, "frustum_bot": geometry.mjGEOM_MESH,
             "sphere": geometry.mjGEOM_SPHERE, "frustum_top": geometry.mjGEOM_MESH,
             "top": geometry.mjGEOM_CYLINDER}
    for batch in (1, 2):
        for color_id in (1, 2, 3):
            name = piece_name(batch, color_id)
            body = model.body(name)
            check(abs(body.mass.item() - piece["mass"]) < 1e-10, f"Incorrect body mass for {name}")
            check(body.geomnum.item() == 6 and body.jntnum.item() == 1, f"Incorrect compound model for {name}")
            visual = model.geom(f"{name}_visual")
            check(visual.contype.item() == 0 and visual.conaffinity.item() == 0, "Visual mesh can collide")
            check(model.joint(f"{name}_joint").type.item() == mujoco.mjtJoint.mjJNT_FREE, "Workpiece has no freejoint")
            for label, expected_type in parts.items():
                geom = model.geom(f"{name}_{label}")
                check(geom.type.item() == expected_type and geom.condim.item() == config["physics"]["condim"],
                      f"Unexpected collider geometry or contact dimension for {name}/{label}")
    with Image.open(ASSETS_DIR / "textures" / "task_board.png") as image:
        code, _, _ = cv2.QRCodeDetector().detectAndDecode(np.asarray(image.convert("L")))
    check(code == config["task_board"]["code"], f"Task-board QR decoded incorrectly: {code!r}")


def verify_cycle(model, config, *, label):
    data = mujoco.MjData(model)
    controller = TurntableController(model, data, config)
    disc, piece = controller.disc, controller.piece
    dt = model.opt.timestep
    ids = [model.body(piece_name(1, color)).id for color in (1, 2, 3)]
    bottom_geoms = [model.geom(f"{piece_name(1, color)}_bottom").id for color in (1, 2, 3)]
    disc_geom = model.geom("arena_turntable_disc").id
    center = np.asarray(disc["center"])
    initial = data.xpos[ids, :2] - center
    max_slip, max_tilt = 0.0, 0.0
    dwell_count = 0
    dwell_angles = []
    dwell_speeds = []
    for _ in range(ceil((disc["period"]+disc["dwell"]+2)/dt)):
        controller.update()
        if controller.completed_cycles:
            break
        if controller.phase == "dwell":
            dwell_count += 1
        mujoco.mj_step(model, data)
        mujoco.mj_kinematics(model, data)
        angle = controller.joint.qpos.item()
        c, s = np.cos(angle), np.sin(angle)
        xy = data.xpos[ids, :2] - center
        slip = np.linalg.norm(xy @ np.array(((c, -s), (s, c))) - initial, axis=1).max()
        tilt = np.degrees(np.arccos(np.clip(data.xmat[ids, 8], -1, 1))).max()
        max_slip, max_tilt = max(max_slip, slip), max(max_tilt, tilt)
        check(np.linalg.norm(xy, axis=1).max() + piece["rim_radius"] < disc["diameter"]/2,
              "A workpiece reached the disc edge")
        if data.time > 0.05:
            pairs = contact_pairs(data)
            check(all(frozenset((disc_geom, geom)) in pairs for geom in bottom_geoms),
                  f"A workpiece lost contact with the disc at {data.time:.4f} s")
        if dwell_count * dt > 0.30:
            dwell_angles.append(angle)
            dwell_speeds.append(abs(controller.joint.qvel.item()))
    check_state(data)
    check(controller.completed_cycles == 1, "Turntable failed to finish a turn-and-dwell cycle")
    check(abs(dwell_count*dt - disc["dwell"]) <= 2*dt, "Dwell duration is incorrect")
    check(dwell_angles and np.ptp(dwell_angles) < radians(0.05) and max(dwell_speeds) < 0.01,
          "Turntable failed to hold its stop angle")
    actual = degrees(controller.joint.qpos.item())
    nominal = 120 * controller.direction
    check(abs(actual - nominal) <= disc["stop_error_deg"] + 0.05, "Stop angle is outside its allowed error")
    check(max_slip < 0.002 and max_tilt < 2.0, "Excessive workpiece slip or tilt during turning")
    mujoco.mj_forward(model, data)
    print(f"{label}: rotated {actual:.3f} deg, held {dwell_count*dt:.3f} s, "
          f"three pieces, slip <= {max_slip*1000:.3f} mm and tilt <= {max_tilt:.3f} deg.")
    return data


def set_piece(data, batch, color, xy, base_z):
    name = piece_name(batch, color)
    joint = data.joint(f"{name}_joint")
    joint.qpos[:] = (*xy, base_z, 1, 0, 0, 0)
    joint.qvel[:] = 0
    return name


def verify_refresh(model, config):
    data = mujoco.MjData(model)
    controller = TurntableController(model, data, config)
    dt = model.opt.timestep
    for _ in range(ceil((controller.travel_duration + 0.5)/dt)):
        controller.update()
        mujoco.mj_step(model, data)
    check(controller.phase == "dwell" and abs(controller.joint.qvel.item()) < 0.02, "Refresh window did not open")
    check(not controller.refresh_second_batch(), "Second batch loaded before the first batch left")
    for job in controller.task.first_batch:
        center = config[ROUGH]["target_centers"][job.rough_target]
        set_piece(data, 1, job.color_id, center, config["workpieces"]["spawn_clearance"])
    check(controller.refresh_second_batch() and not controller.refresh_second_batch(), "Second batch did not load once")
    for _ in range(ceil(0.4/dt)):
        controller.update()
        mujoco.mj_step(model, data)
    check_state(data)
    disc = model.geom("arena_turntable_disc").id
    pairs = contact_pairs(data)
    for color in (1, 2, 3):
        bottom = model.geom(f"{piece_name(2, color)}_bottom").id
        check(frozenset((disc, bottom)) in pairs, "Refreshed piece did not settle on the turntable")
    print("Second batch: three reserved pieces loaded once after the first batch left.")


def verify_scoring(config):
    referee = ArenaReferee(config)
    code = "132+231+213+132"
    task = parse_task_code(code)
    check([(p.color, p.rough_target, p.storage_target) for p in task.first_batch]
          == [("red", 2, 2), ("green", 3, 3), ("blue", 1, 1)], "First task group mapped incorrectly")
    check([(p.color, p.rough_target, p.storage_target) for p in task.second_batch]
          == [("blue", 1, 1), ("red", 3, 2), ("green", 2, 3)], "Second task group mapped incorrectly")
    try:
        parse_task_code("132+221+213+132")
    except ValueError:
        pass
    else:
        raise RuntimeError("Task-code parser accepted a duplicate target")

    x, y = config[ROUGH]["target_centers"][1]
    for index, (diameter, points) in enumerate(zip(config["scoring"]["ring_outer_diameters"],
                                                   config["scoring"]["ring_scores"]), 1):
        boundary = (diameter - 2*config["workpieces"]["rim_radius"]) / 2
        result = referee.score((x+boundary, y), ROUGH, 1)
        check((result.ring, result.points) == (index, points), f"Wrong score on ring {index}'s boundary")
        outside = referee.score((x+boundary+0.00001, y), ROUGH, 1)
        check(outside.ring == (index+1 if index < 6 else 0), f"Wrong score outside ring {index}")
    result = referee.score((x, y), ROUGH, 1, (1, 0, 0))
    check(result.fallen and result.points == 0, "Fallen piece did not score zero")
    p1, p2 = task.first_batch[0], task.second_batch[1]
    valid = referee.score(config[TEMP]["target_centers"][p1.storage_target], TEMP, p1.storage_target)
    wrong = referee.score((5, 5), TEMP, p1.storage_target)
    wrong_target = referee.score(config[TEMP]["target_centers"][1], TEMP, 1)
    check(referee.valid_storage_stack(p2, p1, valid, stable_contact=True), "Valid same-color storage stack rejected")
    check(not referee.valid_storage_stack(p2, p1, wrong, stable_contact=True)
          and not referee.valid_storage_stack(p2, p1, wrong_target, stable_contact=True)
          and not referee.valid_storage_stack(task.second_batch[0], p1, valid, stable_contact=True)
          and not referee.valid_storage_stack(p2, p1, valid, stable_contact=False), "Invalid storage stack accepted")
    return referee


def verify_stacks(model, config, referee):
    data = mujoco.MjData(model)
    task = parse_task_code(config["task_board"]["code"])
    assignments = {item.rough_target: item.color_id for item in task.first_batch}
    piece = config["workpieces"]
    height = piece["section_z"][-1]
    stacks = []
    # Use a deliberate 6 mm offset at target 2 to distinguish the 1-ring and 3-ring scores.
    for number, offset, points in ((1, 0.0, 15), (2, 0.006, 7)):
        center = np.array(config[ROUGH]["target_centers"][number]) + (offset, 0)
        color = assignments[number]
        lower = set_piece(data, 1, color, center, piece["spawn_clearance"])
        upper = set_piece(data, 2, color, center, height+2*piece["spawn_clearance"])
        stacks.append((number, lower, upper, points))
    for _ in range(ceil(1.25/model.opt.timestep)):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    tracked = [model.body(name).id for _, lower, upper, _ in stacks for name in (lower, upper)]
    before = data.xpos[tracked].copy()
    motion = 0.0
    for _ in range(ceil(0.75/model.opt.timestep)):
        mujoco.mj_step(model, data)
        mujoco.mj_kinematics(model, data)
        motion = max(motion, np.linalg.norm(data.xpos[tracked]-before, axis=1).max())
    mujoco.mj_forward(model, data)
    check_state(data)
    check(motion < 0.0001, f"Settled stacks still move by {motion*1000:.3f} mm")
    pairs = contact_pairs(data)
    floor_id = model.geom("arena_floor").id
    for target, lower, upper, points in stacks:
        stack_pair = frozenset((model.geom(f"{lower}_top").id, model.geom(f"{upper}_bottom").id))
        floor_pair = frozenset((model.geom(f"{lower}_bottom").id, floor_id))
        check(stack_pair in pairs and floor_pair in pairs, f"Stack {target} lost physical support")
        b1, b2 = data.body(lower), data.body(upper)
        check(abs(b2.xpos[2]-b1.xpos[2]-height) < 0.0003, "Stack height differs from workpiece height")
        for name in (lower, upper):
            body = data.body(name)
            result = referee.score(body.xpos[:2], ROUGH, target, body.xmat.reshape(3, 3)[:, 2])
            check(not result.fallen and result.points == points, f"Unexpected score for {name}: {result}")
            check(result.tilt_deg < 1.0, f"{name} did not settle upright")
        print(f"Rough target {target}: stable two-layer stack, {points} points per scored base center.")
    print(f"Maximum stack motion over final 0.75 s: {motion*1000:.3f} mm.")
    return data


def projector(renderer, width, height):
    left, right = renderer.scene.camera
    check(left.orthographic and right.orthographic, "Coordinate verification requires an orthographic camera")
    origin = (left.pos + right.pos) / 2
    right_axis = np.cross(left.forward, left.up)
    scale = (left.frustum_top-left.frustum_bottom) / height

    def project(world):
        offset = np.array(world) - origin
        return np.array(((np.dot(offset, right_axis)-left.frustum_center)/scale+(width-1)/2,
                         (left.frustum_top-np.dot(offset, left.up))/scale-0.5))

    return project, scale


def find_center(mask, expected, radius, *, circular):
    x, y = expected
    rx, ry = (radius, radius) if np.isscalar(radius) else radius
    left, top = max(0, int(x-rx-2)), max(0, int(y-ry-2))
    right = min(mask.shape[1], ceil(x+rx+2))
    bottom = min(mask.shape[0], ceil(y+ry+2))
    region = mask[top:bottom, left:right].copy()
    if circular:
        ys, xs = np.ogrid[top:bottom, left:right]
        region &= (xs-x)**2+(ys-y)**2 <= (radius+2)**2
    points = cv2.findNonZero(region.astype(np.uint8))
    check(points is not None and len(points) > 10, f"No feature found near {expected}")
    if circular:
        hull = cv2.convexHull(points)
        center, axes, _ = cv2.fitEllipse(hull)
        check(abs(np.mean(axes)/2-radius) < 2, f"Incorrect circular feature size: {axes}, radius {radius}")
    else:
        bx, by, bw, bh = cv2.boundingRect(points)
        center = (bx+(bw-1)/2, by+(bh-1)/2)
    return np.array(center) + (left, top)


def add_marker(draw, expected, measured, text, offset, label_font, *, centered=False):
    cx, cy = expected
    for a, b in (((-14, 0), (-5, 0)), ((5, 0), (14, 0)), ((0, -14), (0, -5)), ((0, 5), (0, 14))):
        draw.line((cx+a[0], cy+a[1], cx+b[0], cy+b[1]), fill="#0094a9", width=3)
    x, y = measured
    draw.ellipse((x-3, y-3, x+3, y+3), fill="#f0007e")
    x, y = cx+offset[0], cy+offset[1]
    draw.multiline_text((x, y), text, font=label_font, fill="white", stroke_width=2, stroke_fill="#222930",
                        anchor="ma" if centered else "la", align="center", spacing=2)


def verify_registration(renderer, data, color_frame, segmentation, config):
    height, width = color_frame.shape[:2]
    project, scale = projector(renderer, width, height)
    with Image.open(ASSETS_DIR / "textures" / "arena_floor.png") as image:
        texture = np.array(image.convert("RGB"))
    lx, ly = config["arena"]["size"]
    texel = lx/texture.shape[1]
    check(abs(texel-ly/texture.shape[0]) < 1e-8, "Pixels must have square world footprints")
    mask = color_frame.max(axis=2) < 155
    texture_mask = texture.max(axis=2) < 155
    output = Image.fromarray(color_frame)
    draw = ImageDraw.Draw(output)
    label_font = font(18)
    compact_font = font(14)
    max_texture_mm, max_render_mm = 0.0, 0.0
    ring_radius = config["scoring"]["ring_outer_diameters"][-1] / 2
    for zone in ZONES:
        for number, center in config[zone]["target_centers"].items():
            world = (*center, 0)
            site = data.site(target_name(zone, number))
            np.testing.assert_allclose(site.xpos, world, atol=1e-10, rtol=0)
            x, y = center
            expected_texture = np.array(((x+lx/2)/texel-0.5, (ly/2-y)/texel-0.5))
            measured_texture = find_center(texture_mask, expected_texture, ring_radius/texel, circular=True)
            expected = project(world)
            measured = find_center(mask, expected, ring_radius/scale, circular=True)
            max_texture_mm = max(max_texture_mm, dist(expected_texture, measured_texture)*texel*1000)
            max_render_mm = max(max_render_mm, dist(expected, measured)*scale*1000)
            if zone == ROUGH:
                add_marker(draw, expected, measured, f"ROUGH {number}\n({x:+.3f}, {y:+.3f})",
                           (0, -88), compact_font, centered=True)
            else:
                add_marker(draw, expected, measured, f"TEMP {number}  ({x:+.3f}, {y:+.3f})", (64, -10), label_font)

    channels = color_frame.astype(np.int16)
    blue = (channels[:, :, 2] > channels[:, :, 0]+50) & (channels[:, :, 2] > channels[:, :, 1]+50)
    start_radius = np.asarray(config["start_zones"]["size"])/(2*scale)
    for number, (x, y) in config["start_zones"]["centers"].items():
        world = (x, y, 0)
        np.testing.assert_allclose(data.site(f"arena_start_{number}").xpos, world, atol=1e-10)
        expected = project(world)
        measured = find_center(blue, expected, start_radius, circular=False)
        max_render_mm = max(max_render_mm, dist(expected, measured)*scale*1000)
        add_marker(draw, expected, measured, f"START {number}  ({x:+.2f}, {y:+.2f})", (-112, 32), label_font)

    disc = config["material_area"]
    cx, cy = disc["center"]
    world = (cx, cy, disc["height"])
    np.testing.assert_allclose(data.site("arena_turntable_center").xpos, world, atol=1e-10)
    expected = project(world)
    disc_id = data.geom("arena_turntable_disc").id
    fit = find_center(segmentation[:, :, 0] == disc_id, expected, disc["diameter"]/(2*scale), circular=True)
    max_render_mm = max(max_render_mm, dist(expected, fit)*scale*1000)
    add_marker(draw, expected, fit, f"TURNTABLE  ({cx:+.2f}, {cy:+.2f})", (140, -20), label_font)

    check(max_texture_mm < 1 and max_render_mm < 1,
          f"Coordinate mismatch: {max_texture_mm:.3f} mm in texture, {max_render_mm:.3f} mm in rendered frame")
    draw.text((18, 15), f"Coordinate check  |  texture {max_texture_mm:.3f} mm  |  render {max_render_mm:.3f} mm",
              fill="white", font=font(29))
    draw.text((19, 51), "Teal cross: projected world coordinate     Magenta dot: detected feature center",
              fill="white", font=font(21))
    output.save(OUTPUTS / "arena_coord_check.png")
    print(f"Registration: six scoring targets, two starts, one disc; max {max_texture_mm:.3f} mm in texture, "
          f"{max_render_mm:.3f} mm in render.")


def main():
    config = generate_arena()
    model = load_arena()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    verify_geometry(model, data, config)
    referee = verify_scoring(config)
    turning = verify_cycle(model, config, label="Configured turntable")
    if config["material_area"]["stop_error_deg"]:
        reference = deepcopy(config)
        reference["material_area"]["stop_error_deg"] = 0
        verify_cycle(model, reference, label="Exact 120-degree reference")
    verify_refresh(model, config)
    stacking = verify_stacks(model, config, referee)

    OUTPUTS.mkdir(exist_ok=True)
    width, height = config["render"]["top_size"]
    with mujoco.Renderer(model, width=width, height=height) as renderer:
        renderer.update_scene(turning, camera="cam_top")
        frame = renderer.render()
        Image.fromarray(frame).save(OUTPUTS / "arena_top.png")
        renderer.enable_segmentation_rendering()
        segmentation = renderer.render()
        renderer.disable_segmentation_rendering()
        verify_registration(renderer, turning, frame, segmentation, config)
    width, height = config["render"]["close_size"]
    with mujoco.Renderer(model, width=width, height=height) as renderer:
        for snapshot, camera, filename in ((turning, "cam_turntable", "arena_turntable.png"),
                                           (stacking, "cam_rough", "arena_stack_closeup.png")):
            renderer.update_scene(snapshot, camera=camera)
            Image.fromarray(renderer.render()).save(OUTPUTS / filename)
    print("Saved four offscreen acceptance images to outputs/.")


if __name__ == "__main__":
    main()
