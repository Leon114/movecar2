"""Inspect the active crane assembly via read-only SolidWorks COM calls."""

from collections import Counter
import json
from pathlib import Path
import sys
from types import MethodType

import numpy as np
import pythoncom
import win32com.client


SIMULATE = Path(__file__).resolve().parents[1]
EXPECTED = SIMULATE.parent / "model" / "塔吊" / "塔吊_整机装配体.SLDASM"
OUTPUTS = SIMULATE / "outputs"
GROUPS = ("ignore", "link0_base", "link1_yaw", "link2_z", "link3_r",
          "link4_finger_left", "link5_finger_right")
SUBSYSTEMS = ("01_J76与Z轴升降机构", "02_R轴与CAM视觉机构", "03_夹爪机构", "04_公共标准件")
RULES = {
    "01": (
        ("link0_base", ("j-f01_", "j-f02_", "j-f07_", "轴承外圈", "步进电机定子_j76",
                        "步进电机输出轴_j76", "20t主动同步轮", "kw-10a_j76回零")),
        ("link1_yaw", ("j-f03_", "j-f04_", "j-f05_", "j-f06_", "轴承内圈", "60t从动同步轮",
                       "回零金属触发销", "铝型材", "升降尾座", "下端开关固定螺钉")),
        ("link2_z", ("升降滑动体", "z-f01_")),
    ),
    "02": (
        ("link2_z", ("r-f01_", "mgn9_150", "导轨", "r-f04_", "步进电机", "电机驱动金属法兰")),
        ("link3_r", ("mgn9h", "r-f02_", "r-f03_")),
    ),
    "03": (
        ("link4_finger_left", ("o4-f02_", "主动齿轮长夹指")),
        ("link5_finger_right", ("o4-f03_", "从动齿轮长夹指")),
        ("link3_r", ("o4-f01_", "o4-f04_", "单轴舵机", "保持架", "夹爪c形框架")),
    ),
}


def api(obj, name, *args):
    value = getattr(obj, name)
    return value(*args) if args or isinstance(value, MethodType) else value


def optional(obj, name, issues, *args):
    try:
        return api(obj, name, *args)
    except (AttributeError, pythoncom.com_error) as error:
        issues.append(f"{name}: {error}")
        return None


def assembly_path(app):
    document = app.ActiveDoc
    if document is None:
        raise RuntimeError("SolidWorks 当前没有活动文档")
    source = api(document, "GetPathName")
    if not source or Path(source).suffix.lower() != ".sldasm" or not Path(source).samefile(EXPECTED):
        raise RuntimeError(f"活动文档是 {source!r}，预期 {EXPECTED}")
    return document, source


def source_snapshot():
    return {str(path): (status.st_mtime_ns, status.st_size)
            for path in EXPECTED.parent.rglob("*")
            if path.suffix.lower() in {".sldasm", ".sldprt"} and not path.name.startswith("~$")
            for status in (path.stat(),)}


def make_box(values, factor=1000.0):
    if values is None or len(values) != 6:
        return None
    points = np.asarray(values, dtype=float).reshape(2, 3) * factor
    if not np.isfinite(points).all() or np.any(points[1] < points[0]):
        return None
    return {"min": points[0].tolist(), "max": points[1].tolist(),
            "center": points.mean(axis=0).tolist(), "extent": (points[1] - points[0]).tolist()}


def inspect_component(component, parent_path, parent_visible):
    errors = []
    name2 = component.Name2
    instance = name2.rsplit("/", 1)[-1]
    source = api(component, "GetPathName") or ""
    source_path = Path(source)
    path = (*parent_path, instance)
    subsystem = next((folder for folder in SUBSYSTEMS if folder in source_path.parts), None)
    visibility = optional(component, "Visible", errors)
    suppression = optional(component, "GetSuppression2", errors)
    effective_visible = None if visibility is None or suppression is None or parent_visible is None else (
        parent_visible and visibility == 1 and suppression != 0
    )
    record = {
        "id": "/".join(path), "instance": instance, "name2": name2,
        "tree_path": [EXPECTED.name, *path], "parent_id": "/".join(parent_path),
        "source_path": source, "file_name": source_path.name, "subsystem": subsystem,
        "subsystem_code": subsystem[:2] if subsystem else None,
        "source_subdirectory": str(source_path.parent.relative_to(EXPECTED.parent))
        if source and source_path.is_relative_to(EXPECTED.parent) else None,
        "referenced_configuration": optional(component, "ReferencedConfiguration", errors),
        "visibility": visibility, "effective_visible": effective_visible, "suppression": suppression,
        "issues": errors,
    }
    return record


def scan_tree(root):
    assemblies, leaves, open_branches = [], [], []
    handles = {}

    def visit(parent, path=(), visible=True):
        for child in api(parent, "GetChildren") or ():
            row = inspect_component(child, path, visible)
            handle_id = row["id"]
            if handle_id in handles:
                raise RuntimeError(f"装配实例路径重复：{handle_id}")
            handles[handle_id] = child
            extension = Path(row["source_path"]).suffix.lower()
            if extension == ".sldasm":
                assemblies.append(row)
                count_before = len(leaves)
                visit(child, (*path, row["instance"]), row["effective_visible"])
                if len(leaves) == count_before:
                    open_branches.append(handle_id)
                continue
            if extension != ".sldprt":
                row["issues"].append("Unrecognized component file extension")
            transform = optional(child, "Transform2", row["issues"])
            raw = optional(transform, "ArrayData", row["issues"]) if transform is not None else None
            raw = list(raw) if raw is not None else None
            row["transform_solidworks_array_m"] = raw
            matrix = np.eye(4)
            if raw and len(raw) == 16:
                # SolidWorks stores local axis vectors as rows, plus translation and a scale.
                matrix[:3, :3] = np.asarray(raw[:9]).reshape(3, 3).T * raw[12]
                matrix[:3, 3] = np.asarray(raw[9:12]) * 1000
            row["transform_local_to_assembly_mm"] = matrix.tolist() if raw and len(raw) == 16 else None
            row["world_box_mm"] = make_box(optional(child, "GetBox", row["issues"], False, False))
            if row["world_box_mm"] is None:
                row["issues"].append("No world bounding box available in the active state")
            if row["transform_local_to_assembly_mm"] is None:
                row["issues"].append("No instance transform available in the active state")
            leaves.append(row)
    visit(root)
    return assemblies, sorted(leaves, key=lambda row: row["id"]), open_branches, handles


def read_mates(assembly, issues):
    """Read mate endpoints from the existing mate features."""
    mates = []
    feature = optional(assembly, "FirstFeature", issues)
    while feature is not None:
        if api(feature, "GetTypeName2") == "MateGroup":
            item = api(feature, "GetFirstSubFeature")
            while item is not None:
                mate = api(item, "GetSpecificFeature2")
                if mate is not None:
                    count = optional(mate, "GetMateEntityCount", issues)
                    if count:
                        endpoints = []
                        for index in range(count):
                            entity = mate.MateEntity(index)
                            component = entity.ReferenceComponent if entity is not None else None
                            endpoints.append(component.Name2.rsplit("/", 1)[-1] if component else None)
                        mates.append({"name": item.Name, "type": api(item, "GetTypeName2"),
                                      "suppressed": optional(item, "IsSuppressed", issues), "endpoints": endpoints})
                item = api(item, "GetNextSubFeature")
        feature = api(feature, "GetNextFeature")
    return mates


def fixed_mate(row, mates, endpoint_prefixes):
    local_mates = mates.get(row["parent_id"], ())
    return next((mate for mate in local_mates if mate["type"] == "MateLock" and mate["suppressed"] is False
                 and row["instance"] in mate["endpoints"]
                 and any(endpoint and endpoint.lower().startswith(endpoint_prefixes)
                         for endpoint in mate["endpoints"] if endpoint != row["instance"])), None)


def camera_component(row):
    return "02_CAM摄像头机构" in Path(row["source_path"]).parts and row["subsystem_code"] == "02"


def assign(row, mates):
    file = row["file_name"].casefold()
    subsystem = row["subsystem_code"]
    if subsystem == "04" or "std_" in file or "物料" in file:
        return "ignore", "04_公共标准件、STD_ 或物料参考件排除规则", None
    if camera_component(row):
        fixed = fixed_mate(row, mates, ("r-f01_",))
        moving = fixed_mate(row, mates, ("r-f02_", "r-f03_", "hiwin_mgn9h"))
        if bool(fixed) != bool(moving):
            group, mate = ("link2_z", fixed) if fixed else ("link3_r", moving)
            return group, f"相机组件按有效锁合配合归组：{mate['name']}", mate
        return "unclassified", "相机件无唯一的固定或移动侧锁合配合", None
    if subsystem == "01" and "闭口同步带" in file:
        return "link0_base", "同步带为跨刚体传动件；六刚体方案中保留为固定侧静态几何", None
    if subsystem == "01" and ("步进电机输出轴_j76" in file or "20t主动同步轮" in file):
        return "link0_base", "主动端自转未单设自由度；保留为底座侧几何", None
    if subsystem == "03" and "金属圆舵盘" in file:
        mate = fixed_mate(row, mates, ("o4-f02_",))
        if mate:
            return "link4_finger_left", f"舵盘与主动夹指锁合：{mate['name']}", mate
        return "unclassified", "金属舵盘未发现与主动夹指的有效锁合配合", None
    for group, keywords in RULES.get(subsystem, ()):
        if any(keyword in file for keyword in keywords):
            return group, "按所属子目录与源文件名识别", None
    return "unclassified", "源路径及名称未命中规则", None


def geometry_summary(leaves, handles):
    def unique(needle):
        rows = [row for row in leaves if needle in row["file_name"]]
        if len(rows) != 1:
            raise RuntimeError(f"预期恰有一个坐标参照件 {needle}，实际为 {len(rows)}")
        return rows[0]

    def matrix(row):
        return np.asarray(row["transform_local_to_assembly_mm"])

    def center(row):
        return np.asarray(row["world_box_mm"]["center"])

    def normalize(vector):
        return vector / np.linalg.norm(vector)

    def axis(row, toward):
        part = api(handles[row["id"]], "GetModelDoc2")
        box = make_box(part.GetPartBox(True))
        index = int(np.argmax(box["extent"]))
        vector = normalize(matrix(row)[:3, index])
        if np.dot(vector, toward) < 0:
            vector = -vector
        return {"unit_vector": vector.round(10).tolist(), "member": row["id"],
                "part_long_axis": "XYZ"[index], "part_box_mm": box}

    column = unique("J72_20铝型材")
    yaw = unique("RU42_交叉滚子轴承内圈")
    rail = unique("HIWIN_MGN9_150")
    front = unique("R-F03_")
    left = unique("O4-F02_")
    right = unique("O4-F03_")
    camera = unique("MaixCAM_Pro")
    part = api(handles[camera["id"]], "GetModelDoc2")
    bodies = [(body.Name, body, make_box(api(body, "GetBodyBox")))
              for body in part.GetBodies2(0, False)]
    _, _, screen = next(entry for entry in bodies if "屏幕" in entry[0])
    lens_name, lens_body, lens_box = max(
        (entry for entry in bodies if "镜头段" in entry[0]),
        key=lambda entry: np.linalg.norm(np.asarray(entry[2]["center"]) - screen["center"]))
    cylinder = next(surface for face in api(lens_body, "GetFaces")
                    if api(surface := api(face, "GetSurface"), "IsCylinder"))
    parameters = np.asarray(cylinder.CylinderParams)
    facing = normalize(parameters[3:6])
    if np.dot(facing, np.asarray(lens_box["center"]) - screen["center"]) < 0:
        facing = -facing
    local_point = parameters[:3] * 1000
    idx = int(np.argmax(np.abs(facing)))
    face_plane = lens_box["max" if facing[idx] > 0 else "min"][idx]
    local_point += facing * (face_plane - local_point[idx]) / facing[idx]

    def reference(row):
        return {"id": row["id"], "world_box_mm": row["world_box_mm"],
                "part_origin_mm": matrix(row)[:3, 3].round(8).tolist()}

    optical = {**reference(camera), "lens_body": lens_name, "lens_outer_radius_mm": parameters[6] * 1000,
               "lens_front_reference_mm": (matrix(camera) @ np.append(local_point, 1))[:3].round(8).tolist(),
               "view_direction": normalize(matrix(camera)[:3, :3] @ facing).round(10).tolist(),
               "local_view_direction": facing.round(10).tolist(),
               "basis": "镜头圆柱轴，方向由机身屏幕侧指向外侧镜头；端面为模型参考"}
    return {
        "up_axis": axis(column, center(column) - center(yaw)),
        "r_extension_axis": axis(rail, center(front) - center(rail)),
        "yaw_bearing": reference(yaw),
        "active_finger": reference(left),
        "passive_finger": reference(right),
        "camera": optical,
    }


def write_json(filename, value):
    path = OUTPUTS / filename
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def print_report(groups, special, summary):
    print("\n分组方案（按实例计数）")
    for group, rows in groups.items():
        print(f"{group}: {len(rows)}")
        counts = Counter(row["file_name"] for row in rows)
        for filename, count in sorted(counts.items()):
            print(f"  {count:3}  {filename}")
    print("\n摄像头与支架")
    for row in special:
        print(f"  {row['file_name']} | {row['parent_id']} | {row['group']} | {row['reason']}")
    fmt = lambda values: "(" + ", ".join(f"{value:.3f}" for value in values) + ")"
    print("\n坐标（总装 XYZ，mm；方向为单位向量）")
    print("  向上:", fmt(summary["up_axis"]["unit_vector"]))
    print("  R 轴伸出:", fmt(summary["r_extension_axis"]["unit_vector"]))
    for key, label in (("yaw_bearing", "RU42 内圈"), ("active_finger", "主动夹指"),
                       ("passive_finger", "从动夹指"), ("camera", "MaixCAM")):
        row = summary[key]
        box = row["world_box_mm"]
        print(f"  {label}: min {fmt(box['min'])}, max {fmt(box['max'])}; "
              f"盒心 {fmt(box['center'])}; 零件原点 {fmt(row['part_origin_mm'])}")
    cam = summary["camera"]
    print(f"  镜头前端参考 {fmt(cam['lens_front_reference_mm'])}；朝向 {fmt(cam['view_direction'])}")


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    before = source_snapshot()
    app = win32com.client.GetActiveObject("SldWorks.Application")
    document, source = assembly_path(app)
    saved_flag = api(document, "GetSaveFlag")
    configuration = document.ConfigurationManager.ActiveConfiguration
    root = configuration.GetRootComponent3(False)
    if root is None:
        raise RuntimeError("当前配置没有可用的根组件")
    assemblies, leaves, open_branches, handles = scan_tree(root)
    mate_issues, mates = [], {}
    for row in assemblies:
        if "R轴_CAM_伸缩与视觉装配体" in row["instance"] or "O4_夹爪装配体" in row["instance"]:
            model = optional(handles[row["id"]], "GetModelDoc2", mate_issues)
            if model is not None:
                mates[row["id"]] = read_mates(model, mate_issues)
    groups = {key: [] for key in (*GROUPS, "unclassified")}
    special = []
    for row in leaves:
        group, reason, mate = assign(row, mates)
        summary_row = {key: row[key] for key in ("id", "instance", "file_name", "tree_path", "source_path",
                                               "subsystem", "parent_id", "effective_visible", "suppression")}
        summary_row.update(group=group, reason=reason, mate=mate)
        groups[group].append(summary_row)
        if camera_component(row):
            special.append(summary_row)
    metadata_matches = before == source_snapshot()
    dirty_matches = saved_flag == api(document, "GetSaveFlag")
    if not (metadata_matches and dirty_matches):
        raise RuntimeError("扫描期间源文件元数据或文档修改标志改变，请确认其他操作后重试")
    identity = {"source_path": source, "configuration": configuration.Name, "units": "mm",
                "cad_file_metadata_unchanged": metadata_matches, "active_document_dirty_flag": saved_flag}
    OUTPUTS.mkdir(exist_ok=True)
    write_json("sw_assembly_tree.json", {"assembly": identity, "subassemblies": assemblies, "leaves": leaves,
                                        "branches_without_accessible_leaves": open_branches,
                                        "mate_read_issues": mate_issues, "mates": mates})
    coordinates = geometry_summary(leaves, handles)
    write_json("crane_link_groups.json", {
        "assembly": identity, "status": "pending_user_confirmation", "groups": groups,
        "camera_components": special, "coordinates": coordinates,
        "unexpanded_branches": open_branches,
        "incomplete_leaf_data": [row["id"] for row in leaves if row["issues"]],
    })
    print(f"总装：{source} [{configuration.Name}]；{len(assemblies)} 个子装配实例，{len(leaves)} 个零件实例")
    print_report(groups, special, coordinates)
    print(f"未展开子装配：{len(open_branches)}；零件读取警告：{sum(bool(row['issues']) for row in leaves)}")
    print("已写入 outputs/sw_assembly_tree.json 和 outputs/crane_link_groups.json")


if __name__ == "__main__":
    main()
