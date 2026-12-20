"""Export R11 full vehicle (with QR camera) 6 rigid-body STLs and exact CAD kinematics."""

from collections import Counter
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from time import sleep

import numpy as np
import pythoncom
import trimesh
from win32com import client

from sw_inspect_r11 import (
    GROUPS,
    OUTPUTS,
    R11_ROOT,
    SIMULATE,
    TARGET_ASM,
    api,
    make_box,
    open_r11_readonly,
    scan_tree,
)

LINKS = GROUPS[1:]
MESH_DIR = SIMULATE / "assets" / "meshes" / "r11"

# SOLIDWORKS swconst.tlb enumerators (meters, binary STL, assembly coordinates, single file)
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

FASTENER_KW = (
    "螺钉", "螺母", "垫圈", "承压垫", "平垫", "热熔", "绝缘",
    "限压套", "紧定", "铜柱", "止推垫", "摄影固定螺钉",
)


def classify_r11_leaf(row):
    """Map every visible R11 leaf part deterministically into ignore or link0..link5."""
    if not row["effective_visible"]:
        return "ignore", "隐藏或抑制"
    fn = row["file_name"]
    parent = row["parent_id"]

    # Exclude tiny standard fasteners from visual STL meshes (keeps triangle count clean & fast)
    if any(k in fn for k in FASTENER_KW):
        return "ignore", "标准紧固件排除"

    if parent == "" or parent.startswith("CAR-4C-A1_"):
        return "link0_base", "底盘/电控/托盘/QR相机主刚体"

    if parent == "J76_Z轴_回转与升降装配体-1":
        if any(k in fn for k in ("J-F03_", "J-F04_", "J-F05_", "J-F06_", "轴承内圈", "60T从动同步轮", "中心定厚垫组")):
            return "link1_yaw", "J76 回转转子侧"
        return "link0_base", "J76 固定定子与同步带侧"

    if parent.endswith("J72_升降模组-1"):
        if "升降滑动体" in fn:
            return "link2_z", "J72 垂直升降滑块"
        return "link1_yaw", "J72 立柱与限位开关"

    if parent == "SIM-02_R150及随动夹爪-1":
        # In R11, HIWIN_MGN9H slider is bolted to fixed R-F01 carbon plate (link2_z),
        # while the 200mm R2_MGN9_200 rail + R-F02 toothed rack telescope forward together as link3_r!
        if any(k in fn for k in ("R2_MGN9_200", "R-F02_", "R-F06_", "MaixCAM_Pro")):
            return "link3_r", "R 轴伸缩运动侧（导轨/齿条/随动支架/MaixCAM）"
        return "link2_z", "R 轴固定侧（碳板/滑块/驱动电机与齿轮）"

    if parent.endswith("O4_夹爪装配体-1"):
        if "O4-F02_" in fn or "金属圆舵盘" in fn:
            return "link4_finger_left", "主动夹指与舵盘"
        if "O4-F03_" in fn:
            return "link5_finger_right", "从动夹指"
        return "link3_r", "夹爪固定框架与舵机"

    return "unclassified", f"未匹配规则: parent={parent}, file={fn}"


def normalize(v):
    arr = np.asarray(v, dtype=float)
    n = np.linalg.norm(arr)
    return (arr / n) if n > 1e-12 else arr


def get_pref(app, kind, code):
    return api(app, f"GetUserPreference{kind}", code)


def set_pref(app, kind, code, value):
    if get_pref(app, kind, code) != value:
        api(app, f"SetUserPreference{kind}", code, value)


def set_visible(comp, desired):
    if comp.Visible != desired:
        comp.Visible = desired


def retry(action):
    for attempt in range(5):
        try:
            return action()
        except pythoncom.com_error as exc:
            if exc.hresult not in (-2147418111, -2147417846) or attempt == 4:
                raise
            sleep(0.25)


def extract_camera_optical(row, comp, hint_lens="镜头", hint_back="屏幕"):
    """Extract camera lens front position and optical direction in assembly mm."""
    mat = np.asarray(row["transform_local_to_assembly_mm"], dtype=float)
    part = api(comp, "GetModelDoc2")
    bodies = []
    for body in part.GetBodies2(0, False) or ():
        box = make_box(api(body, "GetBodyBox"))
        if box:
            bodies.append((body.Name, body, box))
    info = {
        "id": row["id"],
        "file_name": row["file_name"],
        "world_box_mm": row["world_box_mm"],
        "part_origin_mm": mat[:3, 3].round(4).tolist(),
        "bodies": [{"name": n, "center": b["center"], "extent": b["extent"]} for n, _, b in bodies],
    }
    # Try finding cylindrical lens surface
    lens_candidates = [b for b in bodies if hint_lens in b[0]] or bodies
    back_candidates = [b for b in bodies if hint_back in b[0]]
    back_center = np.asarray(back_candidates[0][2]["center"]) if back_candidates else np.mean(
        [np.asarray(b[2]["center"]) for b in bodies], axis=0
    ) if bodies else np.zeros(3)

    best_cyl = None
    best_dist = -1.0
    for bname, body, bbox in lens_candidates:
        c_dist = float(np.linalg.norm(np.asarray(bbox["center"]) - back_center))
        for face in api(body, "GetFaces") or ():
            surf = api(face, "GetSurface")
            if surf is not None and api(surf, "IsCylinder"):
                params = np.asarray(surf.CylinderParams, dtype=float)
                radius_mm = float(params[6] * 1000.0)
                if 2.0 <= radius_mm <= 18.0 and c_dist >= best_dist:
                    best_dist = c_dist
                    best_cyl = (bname, bbox, params)

    if best_cyl is not None:
        bname, bbox, params = best_cyl
        facing = normalize(params[3:6])
        if np.dot(facing, np.asarray(bbox["center"]) - back_center) < 0:
            facing = -facing
        lp = params[:3] * 1000.0
        idx = int(np.argmax(np.abs(facing)))
        plane = bbox["max" if facing[idx] > 0 else "min"][idx]
        lp = lp + facing * (plane - lp[idx]) / facing[idx]
        world_pt = (mat @ np.append(lp, 1.0))[:3]
        world_dir = normalize(mat[:3, :3] @ facing)
        info["lens_body"] = bname
        info["lens_radius_mm"] = round(float(params[6] * 1000.0), 3)
        info["lens_front_mm"] = world_pt.round(4).tolist()
        info["view_direction"] = world_dir.round(8).tolist()
    return info


def extract_tray_cups(row, comp):
    """Extract the 3 circular tray cup centers & rim height from A167_紧凑三点支架."""
    mat = np.asarray(row["transform_local_to_assembly_mm"], dtype=float)
    part = api(comp, "GetModelDoc2")
    cyls = []
    for body in part.GetBodies2(0, False) or ():
        for face in api(body, "GetFaces") or ():
            surf = api(face, "GetSurface")
            if surf is not None and api(surf, "IsCylinder"):
                params = np.asarray(surf.CylinderParams, dtype=float)
                radius_mm = float(params[6] * 1000.0)
                if 20.0 <= radius_mm <= 40.0:
                    wpt = (mat @ np.append(params[:3] * 1000.0, 1.0))[:3]
                    wdir = normalize(mat[:3, :3] @ params[3:6])
                    cyls.append((wpt, wdir, radius_mm))
    # Cluster cylindrical faces by horizontal (X, Z) proximity (within 5 mm)
    clusters = []
    for wpt, wdir, rad in cyls:
        placed = False
        for cl in clusters:
            if np.hypot(wpt[0] - cl["pts"][0][0], wpt[2] - cl["pts"][0][2]) < 6.0:
                cl["pts"].append(wpt)
                cl["rads"].append(rad)
                placed = True
                break
        if not placed:
            clusters.append({"pts": [wpt], "rads": [rad]})
    cups = []
    for cl in clusters:
        arr = np.asarray(cl["pts"])
        cups.append({
            "x_mm": round(float(arr[:, 0].mean()), 3),
            "y_mm": round(float(arr[:, 1].mean()), 3),
            "z_mm": round(float(arr[:, 2].mean()), 3),
            "inner_r_mm": round(float(min(cl["rads"])), 3),
            "outer_r_mm": round(float(max(cl["rads"])), 3),
            "face_count": len(cl["rads"]),
        })
    cups.sort(key=lambda c: c["x_mm"])
    return cups


def extract_kinematics(leaves, handles):
    def find_one(substr):
        rows = [r for r in leaves if r["effective_visible"] and substr in r["file_name"]]
        if len(rows) != 1:
            raise RuntimeError(f"期望恰有 1 个 {substr}，实际 {len(rows)}")
        return rows[0]

    def axis_long(row, toward):
        mat = np.asarray(row["transform_local_to_assembly_mm"], dtype=float)
        part = api(handles[row["id"]], "GetModelDoc2")
        box = make_box(part.GetPartBox(True))
        idx = int(np.argmax(box["extent"]))
        v = normalize(mat[:3, idx])
        if np.dot(v, toward) < 0:
            v = -v
        return v

    col = find_one("J72_20铝型材")
    yaw_inner = find_one("RU42_交叉滚子轴承内圈")
    rail = find_one("R2_MGN9_200")
    rack = find_one("R-F02_R2_200")
    slider = find_one("HIWIN_MGN9H")
    claw_c = find_one("O4-F01_")
    f_left = find_one("O4-F02_")
    f_right = find_one("O4-F03_")
    horn = find_one("金属圆舵盘")
    spacer = find_one("从动轴定距管")
    maix = find_one("MaixCAM_Pro")
    qr_cam = find_one("QR01_扫码摄像头")
    trays = find_one("A167_紧凑三点支架")
    wheels = [r for r in leaves if r["effective_visible"] and "麦克纳姆轮" in r["file_name"]]

    c_col = np.asarray(col["world_box_mm"]["center"])
    c_yaw = np.asarray(yaw_inner["world_box_mm"]["center"])
    c_rail = np.asarray(rail["world_box_mm"]["center"])
    c_claw = np.asarray(claw_c["world_box_mm"]["center"])

    up_vec = axis_long(col, c_col - c_yaw)
    r_vec = axis_long(rail, c_claw - c_rail)

    wheel_centers = [w["world_box_mm"]["center"] for w in wheels]
    wheel_min_y = min(w["world_box_mm"]["min"][1] for w in wheels)

    # Finger pivot centers: horn center for active finger, spacer center for passive finger
    return {
        "units": "mm",
        "cad_up_axis": up_vec.round(8).tolist(),
        "r_extension_axis": r_vec.round(8).tolist(),
        "yaw_axis_center_mm": c_yaw.round(4).tolist(),
        "z_column_box_mm": col["world_box_mm"],
        "r_rail_box_mm": rail["world_box_mm"],
        "r_rack_box_mm": rack["world_box_mm"],
        "r_slider_box_mm": slider["world_box_mm"],
        "claw_frame_box_mm": claw_c["world_box_mm"],
        "finger_left_pivot_mm": horn["world_box_mm"]["center"],
        "finger_right_pivot_mm": spacer["world_box_mm"]["center"],
        "finger_left_box_mm": f_left["world_box_mm"],
        "finger_right_box_mm": f_right["world_box_mm"],
        "wheel_centers_mm": wheel_centers,
        "wheel_center_mean_mm": np.mean(wheel_centers, axis=0).round(4).tolist(),
        "wheel_min_y_mm": round(float(wheel_min_y), 4),
        "tray_bracket_box_mm": trays["world_box_mm"],
        "tray_cups_mm": extract_tray_cups(trays, handles[trays["id"]]),
        "maixcam": extract_camera_optical(maix, handles[maix["id"]], "镜头", "屏幕"),
        "qr_camera": extract_camera_optical(qr_cam, handles[qr_cam["id"]], "镜头", "芯片"),
    }


def export_one(doc, path):
    export_data = client.VARIANT(pythoncom.VT_DISPATCH, None)
    err = client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warn = client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    ok = doc.Extension.SaveAs(str(path), 0, SILENT_COPY, export_data, err, warn)
    if not (ok and err.value == 0 and path.is_file()):
        raise RuntimeError(f"导出 {path.name} 失败 (ok={ok}, err={err.value}, warn={warn.value})")
    print(f"  已导出 {path.name} ({path.stat().st_size:,} bytes, warn={warn.value})", flush=True)


def main():
    sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
    sys.stderr.reconfigure(encoding="utf-8")
    app, doc, launched, opened_by_us = open_r11_readonly()
    try:
        try:
            doc.ResolveAllLightWeightComponents(True)
        except Exception:
            pass
        cfg = doc.ConfigurationManager.ActiveConfiguration
        root = cfg.GetRootComponent3(False)
        assemblies, leaves, open_branches, handles = scan_tree(root)
        if open_branches:
            raise RuntimeError(f"存在未展开子装配: {open_branches}")

        groups = {g: [] for g in (*GROUPS, "unclassified")}
        for r in leaves:
            g, reason = classify_r11_leaf(r)
            groups[g].append({"id": r["id"], "file_name": r["file_name"], "parent_id": r["parent_id"], "reason": reason})
        if groups["unclassified"]:
            raise RuntimeError(f"存在未分类零件: {groups['unclassified'][:5]}")

        print("=== R11 分组汇总 ===", flush=True)
        for g in GROUPS:
            print(f"  {g:20s}: {len(groups[g]):3d} 个零件", flush=True)

        kin = extract_kinematics(leaves, handles)
        OUTPUTS.mkdir(exist_ok=True)
        (OUTPUTS / "r11_kinematics.json").write_text(
            json.dumps(kin, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        (OUTPUTS / "r11_link_groups.json").write_text(
            json.dumps({"assembly": str(TARGET_ASM), "configuration": cfg.Name, "groups": groups}, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        print("已写入 outputs/r11_kinematics.json 与 outputs/r11_link_groups.json", flush=True)

        # Export requested links (default all 6) without modifying native CAD files
        target_links = [a for a in sys.argv[1:] if a in LINKS] or list(LINKS)
        selected = {g: {row["id"] for row in groups[g]} for g in LINKS}
        all_leaf_ids = [r["id"] for r in leaves]
        orig_vis = {lid: handles[lid].Visible for lid in all_leaf_ids}
        orig_prefs = [(k, c, get_pref(app, k, c)) for k, c, _ in PREFERENCES]

        MESH_DIR.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=MESH_DIR.parent, prefix=".r11-exp-") as tmp:
            staging = Path(tmp)
            try:
                for k, c, v in PREFERENCES:
                    set_pref(app, k, c, v)
                for name in target_links:
                    target_set = selected[name]
                    for lid in all_leaf_ids:
                        set_visible(handles[lid], 1 if lid in target_set else 0)
                    export_one(doc, staging / f"{name}.stl")
            finally:
                for lid in all_leaf_ids:
                    retry(lambda lid=lid: set_visible(handles[lid], orig_vis[lid]))
                for k, c, v in orig_prefs:
                    retry(lambda k=k, c=c, v=v: set_pref(app, k, c, v))

            # Validate STLs & record exact STL bounds in meters
            stl_meta = {}
            for name in LINKS:
                src = staging / f"{name}.stl"
                dst = MESH_DIR / f"{name}.stl"
                if name in target_links:
                    mesh = trimesh.load_mesh(src, file_type="stl", process=False)
                    if len(mesh.faces) == 0 or not np.isfinite(mesh.vertices).all():
                        raise RuntimeError(f"{name}.stl 网格无效")
                    src.replace(dst)
                else:
                    mesh = trimesh.load_mesh(dst, file_type="stl", process=False)
                stl_meta[name] = {
                    "triangles": int(len(mesh.faces)),
                    "bounds_m": mesh.bounds.round(6).tolist(),
                    "extent_mm": ((mesh.bounds[1] - mesh.bounds[0]) * 1000.0).round(3).tolist(),
                }
                print(f"  校验通过 {name}.stl: {len(mesh.faces):,} 三角面, 尺寸 {stl_meta[name]['extent_mm']} mm", flush=True)
            kin["stl_summary"] = stl_meta
            (OUTPUTS / "r11_kinematics.json").write_text(
                json.dumps(kin, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        print("R11_EXPORT_OK", flush=True)
    finally:
        if opened_by_us:
            try:
                app.CloseDoc(api(doc, "GetTitle"))
            except Exception:
                pass
        if launched:
            try:
                app.ExitApp()
            except Exception:
                pass


if __name__ == "__main__":
    main()
