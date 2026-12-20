"""Export the six confirmed crane links without saving any native CAD documents."""

from hashlib import file_digest
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from time import sleep
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pythoncom
import trimesh
from win32com import client

from sw_inspect_assembly import GROUPS, OUTPUTS, SIMULATE, api, assembly_path, scan_tree, source_snapshot


LINKS = GROUPS[1:]
PLAN_PATH = OUTPUTS / "crane_link_groups.json"
TREE_PATH = OUTPUTS / "sw_assembly_tree.json"
MESH_DIR = SIMULATE / "assets" / "meshes" / "crane"
PALETTE = [(43, 100, 160), (29, 146, 148), (235, 167, 46), (222, 93, 62), (127, 88, 185), (65, 149, 82)]

# SOLIDWORKS swconst.tlb enumerators, verified against the installed 2026 typelib.
PREFERENCES = (
    ("Toggle", 69, True),      # swSTLBinaryFormat
    ("Toggle", 70, False),     # swSTLShowInfoOnSave
    ("Toggle", 71, True),      # swSTLDontTranslateToPositive
    ("Toggle", 72, True),      # swSTLComponentsIntoOneFile
    ("Toggle", 73, False),     # swSTLCheckForInterference
    ("Toggle", 191, False),    # swSTLPreview
    ("IntegerValue", 211, 2),  # swExportStlUnits = swMETER
    ("StringValue", 134, ""),  # swExportOutputCoordinateSystem = original assembly coordinates
)
SILENT_COPY = 1 | 2
ORIGIN_TOLERANCE = 0.0012


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def source_hashes():
    hashes = {}
    for path, metadata in source_snapshot().items():
        with open(path, "rb") as stream:
            hashes[path] = (metadata, file_digest(stream, "sha256").hexdigest())
    return hashes


def get_preference(app, kind, code):
    return api(app, f"GetUserPreference{kind}", code)


def set_preference(app, kind, code, value):
    if get_preference(app, kind, code) != value:
        api(app, f"SetUserPreference{kind}", code, value)
    require(get_preference(app, kind, code) == value, f"无法设置或恢复 SolidWorks STL 选项 {code}")


def retry_restore(action):
    for attempt in range(5):
        try:
            action()
            return
        except pythoncom.com_error as error:
            if error.hresult not in (-2147418111, -2147417846) or attempt == 4:
                raise
            sleep(0.25)


def validate_active(plan, tree, document, source):
    configuration = document.ConfigurationManager.ActiveConfiguration
    require(plan["status"] == "confirmed", "分组 JSON 尚未标为已确认")
    require(Path(plan["assembly"]["source_path"]).samefile(source)
            and plan["assembly"]["configuration"] == configuration.Name,
            "活动装配体或配置与已确认方案不一致")
    require(not plan["groups"]["unclassified"], "仍有未分类零件")
    _, leaves, inaccessible, handles = scan_tree(configuration.GetRootComponent3(False))
    require(not inaccessible, "活动配置有无法展开的装配分支")
    current = {row["id"]: row for row in leaves}
    baseline = {row["id"]: row for row in tree["leaves"]}
    selected = {name: {row["id"] for row in plan["groups"][name]} for name in GROUPS}
    require(all(selected[name] for name in LINKS), "有刚体没有已确认的零件")
    require(set().union(*selected.values()) == set(current) == set(baseline)
            and sum(map(len, selected.values())) == len(current), "分组未唯一覆盖当前装配树")
    for key, row in current.items():
        previous = baseline[key]
        require(Path(row["source_path"]).samefile(previous["source_path"])
                and row["referenced_configuration"] == previous["referenced_configuration"]
                and row["suppression"] == previous["suppression"]
                and np.allclose(row["transform_local_to_assembly_mm"],
                                previous["transform_local_to_assembly_mm"], atol=1e-6, rtol=0),
                f"实例源、姿态或抑制状态已变化：{key}")
    for key in set().union(*(selected[name] for name in LINKS)):
        require(current[key]["effective_visible"], f"目标实例当前不可见或未解析：{key}")
    return selected, current, handles


def exact_component_bounds(component, row):
    transform = np.asarray(row["transform_local_to_assembly_mm"])
    rotation, translation = transform[:3, :3], transform[:3, 3] / 1000
    body_info = client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_VARIANT, None)
    bodies = component.GetBodies3(0, body_info) or ()
    require(len(bodies) > 0, f"零件无可导出的实心体：{row['id']}")
    ranges = []
    for body in bodies:
        bounds = []
        for sign in (-1, 1):
            levels = []
            for axis in range(3):
                direction = rotation[axis] * sign
                ok, *point = body.GetExtremePoint(*map(float, direction), 0., 0., 0.)
                require(ok, f"读取实体极值失败：{row['id']}")
                levels.append(float(rotation[axis] @ point + translation[axis]))
            bounds.append(levels)
        ranges.append(bounds)
    ranges = np.asarray(ranges)
    return np.stack((ranges[:, 0].min(axis=0), ranges[:, 1].max(axis=0)))


def set_visible(component, desired):
    if component.Visible != desired:
        component.Visible = desired
    require(component.Visible == desired, f"可见状态写入失败：{component.Name2}")


def export_one(document, path):
    require(path.suffix.lower() == ".stl" and path.parent.is_dir(), "禁止导出到非 STL 目标")
    export_data = client.VARIANT(pythoncom.VT_DISPATCH, None)
    error_code = client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warning_code = client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    ok = document.Extension.SaveAs(str(path), 0, SILENT_COPY, export_data, error_code, warning_code)
    errors, warnings = error_code.value, warning_code.value
    require(ok and errors == 0 and path.is_file(), f"{path.name} 导出失败，errors={errors}, warnings={warnings}")
    print(f"  SolidWorks 已写入 {path.name}，警告代码 {warnings}", flush=True)


def export_links(staging, plan, tree):
    app = client.GetActiveObject("SldWorks.Application")
    document, source = assembly_path(app)
    require(document.SelectionManager.GetSelectedObjectCount2(-1) == 0, "当前有选区，请清除后再导出整组")
    source_before = source_hashes()
    dirty_before = bool(api(document, "GetSaveFlag"))
    selected, current, handles = validate_active(plan, tree, document, source)
    original = {key: obj.Visible for key, obj in handles.items()}
    prefs = [(kind, code, get_preference(app, kind, code)) for kind, code, _ in PREFERENCES]
    print(f"导出前 STL 选项：{prefs}", flush=True)
    expected = {}
    for name in LINKS:
        bounds = [exact_component_bounds(handles[key], current[key]) for key in sorted(selected[name])]
        expected[name] = np.stack((np.min(bounds, axis=0)[0], np.max(bounds, axis=0)[1]))
    print(f"已读取 {sum(len(selected[name]) for name in LINKS)} 个目标实例的 CAD 实体极值", flush=True)
    restore_errors = []
    try:
        for kind, code, value in PREFERENCES:
            set_preference(app, kind, code, value)
        for name in LINKS:
            for key in current:
                set_visible(handles[key], int(key in selected[name]))
            require({key for key in current if handles[key].Visible == 1} == selected[name],
                    f"{name} 实际可见实例与确认方案不一致")
            _, active_path = assembly_path(app)
            require(active_path == source, "导出期间活动文档发生变化")
            export_one(document, staging / f"{name}.stl")
    finally:
        for key in current:
            try:
                retry_restore(lambda: set_visible(handles[key], original[key]))
            except Exception as error:
                restore_errors.append(f"{key}: {error}")
        for kind, code, value in prefs:
            try:
                retry_restore(lambda: set_preference(app, kind, code, value))
            except Exception as error:
                restore_errors.append(f"preference {code}: {error}")
        require(all(obj.Visible == original[key] for key, obj in handles.items()), "恢复后组件可见性不一致")
        require(source_hashes() == source_before, "源 CAD 文件的 SHA-256 或文件元数据发生变化")
        require(not restore_errors, f"恢复 SolidWorks 状态失败：{restore_errors}")
        dirty_after = bool(api(document, "GetSaveFlag"))
        print(f"已恢复并核对 {len(handles)} 个组件的可见性和全部 STL 选项；"
              f"{len(source_before)} 份 CAD 文件 SHA-256 一致；"
              f"文档修改标记 {dirty_before} -> {dirty_after}", flush=True)
    return expected


def validate_stls(staging, expected, up):
    all_bounds = []
    for name in LINKS:
        path = staging / f"{name}.stl"
        with path.open("rb") as stream:
            header = stream.read(84)
        require(len(header) == 84, f"{path.name} 无完整 STL 头")
        count = struct.unpack_from("<I", header, 80)[0]
        require(count > 0 and path.stat().st_size == 84 + count*50, f"{path.name} 不是非空二进制 STL")
        mesh = trimesh.load_mesh(path, file_type="stl", process=False)
        require(np.isfinite(mesh.vertices).all() and len(mesh.faces) == count, f"{path.name} 面片或坐标异常")
        bounds = mesh.bounds
        delta = np.max(np.abs(bounds - expected[name]))
        require(delta <= ORIGIN_TOLERANCE, f"{name} 与世界坐标 CAD 边界相差 {delta*1000:.3f} mm；"
                f"STL={bounds.tolist()}，CAD={expected[name].tolist()}")
        all_bounds.append(bounds)
        print(f"{name}: {count:,} triangles, CAD boundary delta {delta*1000:.3f} mm")
    combined = np.stack((np.min(all_bounds, axis=0)[0], np.max(all_bounds, axis=0)[1]))
    size = combined[1] - combined[0]
    check_axis = int(np.argmax(np.abs(up)))
    height = size[check_axis]
    require(0.2 <= height <= 0.45, f"整机高度越界：{height:.6f} m")
    print(f"总装范围 (m): {combined.tolist()}，XYZ 尺寸 {size.round(6).tolist()}，高度 {height:.6f} m")
    return combined


def vector(numbers):
    return " ".join(f"{number:.9g}" for number in numbers)


def render_check(staging, bounds, path):
    width, height = 480, 500
    root = ET.Element("mujoco")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth=str(width), offheight=str(height))
    ET.SubElement(vis, "headlight", ambient="0.35 0.35 0.35", diffuse="0.53 0.53 0.53", specular="0.08 0.08 0.08")
    assets, world = ET.SubElement(root, "asset"), ET.SubElement(root, "worldbody")
    files = {}
    for name, color in zip(LINKS, PALETTE):
        contents = (staging / f"{name}.stl").read_bytes()
        face_count = struct.unpack_from("<I", contents, 80)[0]
        # Keep the native STL intact. Split only the in-memory renderer copies at the decoder limit.
        limit = 160_000
        for start in range(0, face_count, limit):
            end = min(start+limit, face_count)
            mesh_name = f"{name}_{start // limit}"
            filename = mesh_name + ".stl"
            files[filename] = contents[:80] + struct.pack("<I", end-start) + contents[84+start*50:84+end*50]
            ET.SubElement(assets, "mesh", name=mesh_name, file=filename, inertia="shell")
            ET.SubElement(world, "geom", name=mesh_name, type="mesh", mesh=mesh_name, contype="0", conaffinity="0",
                          rgba=vector((*[value/255 for value in color], 1)))
    # Every view uses the same scale and draws the untransformed STL files over one another.
    center = bounds.mean(axis=0)
    span = np.max(bounds[1] - bounds[0]) * 1.19
    views = (
        ("Front", "+X right  /  +Y up", (0, 0, 1), (1, 0, 0, 0, 1, 0)),
        ("Right", "-Z right  /  +Y up", (1, 0, 0), (0, 0, -1, 0, 1, 0)),
        ("Top", "+X right  /  -Z up", (0, 1, 0), (1, 0, 0, 0, 0, -1)),
    )
    for label, _, normal, axes in views:
        pos = center + np.asarray(normal) * 1.3
        ET.SubElement(world, "camera", name=label, projection="orthographic", fovy=str(span),
                      pos=vector(pos), xyaxes=vector(axes))
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=files)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    canvas = Image.new("RGB", (1504, 670), "#f3f5f8")
    draw = ImageDraw.Draw(canvas)
    font_dir = Path("C:/Windows/Fonts")
    title = ImageFont.truetype(str(font_dir / "arialbd.ttf"), 32)
    label_font = ImageFont.truetype(str(font_dir / "arialbd.ttf"), 21)
    body = ImageFont.truetype(str(font_dir / "arial.ttf"), 17)
    draw.text((24, 18), "Crane STL export check", font=title, fill="#152535")
    draw.text((25, 60), "Shared SolidWorks assembly origin   /   Orthographic views   /   Scale in meters",
              font=body, fill="#466072")
    with mujoco.Renderer(model, width=width, height=height) as renderer:
        for index, (label, axes, _, _) in enumerate(views):
            x = 20 + index * 492
            y = 113
            renderer.update_scene(data, camera=label)
            frame = renderer.render().copy()
            renderer.enable_segmentation_rendering()
            background = renderer.render()[:, :, 0] < 0
            renderer.disable_segmentation_rendering()
            frame[background] = (231, 237, 243)
            canvas.paste(Image.fromarray(frame), (x, y))
            draw.text((x+8, 87), label, font=label_font, fill="#152535")
            draw.text((x+79, 91), axes, font=body, fill="#466072")
            scale_width = round(0.05*height/span)
            sx, sy = x+18, y+height-24
            draw.line((sx, sy, sx+scale_width, sy), fill="#2e4658", width=3)
            for stop in (sx, sx+scale_width):
                draw.line((stop, sy-4, stop, sy+4), fill="#2e4658", width=2)
            draw.text((sx, sy-23), "50 mm", font=body, fill="#2e4658")
    for index, (name, color) in enumerate(zip(LINKS, PALETTE)):
        x = 25 + index * 245
        draw.rounded_rectangle((x, 633, x+20, 651), radius=4, fill=color)
        draw.text((x+29, 632), name, font=body, fill="#152535")
    canvas.save(path)


def main():
    sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
    sys.stderr.reconfigure(encoding="utf-8")
    plan, tree = load_json(PLAN_PATH), load_json(TREE_PATH)
    MESH_DIR.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=MESH_DIR.parent, prefix=".crane-export-") as temporary:
        staging = Path(temporary)
        expected = export_links(staging, plan, tree)
        bounds = validate_stls(staging, expected, plan["coordinates"]["up_axis"]["unit_vector"])
        for name in LINKS:
            filename = name + ".stl"
            (staging / filename).replace(MESH_DIR / filename)
        proof = staging / "stl_export_check.png"
        render_check(MESH_DIR, bounds, proof)
        proof.replace(OUTPUTS / proof.name)
    print(f"已交付六份 STL：{MESH_DIR}；三视图：{OUTPUTS / 'stl_export_check.png'}")


if __name__ == "__main__":
    main()
