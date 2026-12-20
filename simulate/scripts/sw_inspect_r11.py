"""Read-only SolidWorks COM inspector for R11 full vehicle + QR camera assembly."""

from collections import Counter
import json
from pathlib import Path
import sys
from types import MethodType

import numpy as np
import pythoncom
import win32com.client


SIMULATE = Path(__file__).resolve().parents[1]
R11_ROOT = SIMULATE / "assets" / "Car" / "02_含五档扫码相机试装"
TARGET_ASM = R11_ROOT / "QR01_R11扫码摄像头五档试装.SLDASM"
OUTPUTS = SIMULATE / "outputs"

GROUPS = (
    "ignore",
    "link0_base",
    "link1_yaw",
    "link2_z",
    "link3_r",
    "link4_finger_left",
    "link5_finger_right",
)


def api(obj, name, *args):
    value = getattr(obj, name)
    return value(*args) if args or isinstance(value, MethodType) else value


def optional(obj, name, issues, *args):
    try:
        return api(obj, name, *args)
    except (AttributeError, pythoncom.com_error) as error:
        issues.append(f"{name}: {error}")
        return None


def make_box(values, factor=1000.0):
    if values is None or len(values) != 6:
        return None
    points = np.asarray(values, dtype=float).reshape(2, 3) * factor
    if not np.isfinite(points).all() or np.any(points[1] < points[0]):
        return None
    return {
        "min": points[0].tolist(),
        "max": points[1].tolist(),
        "center": points.mean(axis=0).tolist(),
        "extent": (points[1] - points[0]).tolist(),
    }


def open_r11_readonly():
    """Attach to running SolidWorks or start a new instance, opening TARGET_ASM read-only."""
    launched = False
    try:
        app = win32com.client.GetActiveObject("SldWorks.Application")
        print("已连接到运行中的 SolidWorks 实例", flush=True)
    except pythoncom.com_error:
        print("正在后台启动 SolidWorks COM 实例...", flush=True)
        app = win32com.client.Dispatch("SldWorks.Application")
        app.Visible = False
        launched = True

    # Check if already open
    doc = app.ActiveDoc
    if doc is not None:
        p = api(doc, "GetPathName") or ""
        if p and Path(p).exists() and Path(p).samefile(TARGET_ASM):
            print(f"复用已打开的装配体：{p}", flush=True)
            return app, doc, launched, False

    errors = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warnings = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    # swDocASSEMBLY = 2, swOpenDocOptions_Silent (1) | swOpenDocOptions_ReadOnly (2) = 3
    print(f"正在只读打开：{TARGET_ASM}", flush=True)
    doc = app.OpenDoc6(str(TARGET_ASM), 2, 1 | 2, "", errors, warnings)
    if doc is None:
        raise RuntimeError(f"无法打开 {TARGET_ASM} (errors={errors.value}, warnings={warnings.value})")
    print(f"打开成功 (errors={errors.value}, warnings={warnings.value})", flush=True)
    return app, doc, launched, True


def inspect_component(component, parent_path, parent_visible):
    errors = []
    name2 = component.Name2
    instance = name2.rsplit("/", 1)[-1]
    source = api(component, "GetPathName") or ""
    source_path = Path(source)
    path = (*parent_path, instance)
    visibility = optional(component, "Visible", errors)
    suppression = optional(component, "GetSuppression2", errors)
    # swComponentSuppressed = 0, swComponentLightweight = 1, swComponentFullyResolved = 2
    effective_visible = (
        None
        if visibility is None or suppression is None or parent_visible is None
        else (parent_visible and visibility == 1 and suppression != 0)
    )
    rel_dir = None
    if source:
        try:
            rel_dir = str(source_path.parent.relative_to(R11_ROOT))
        except ValueError:
            rel_dir = str(source_path.parent)
    return {
        "id": "/".join(path),
        "instance": instance,
        "name2": name2,
        "parent_id": "/".join(parent_path),
        "source_path": source,
        "file_name": source_path.name,
        "source_rel_dir": rel_dir,
        "referenced_configuration": optional(component, "ReferencedConfiguration", errors),
        "visibility": visibility,
        "effective_visible": effective_visible,
        "suppression": suppression,
        "issues": errors,
    }


def scan_tree(root):
    assemblies, leaves, open_branches = [], [], []
    handles = {}

    def visit(parent, path=(), visible=True):
        for child in api(parent, "GetChildren") or ():
            row = inspect_component(child, path, visible)
            hid = row["id"]
            if hid in handles:
                raise RuntimeError(f"重复实例路径：{hid}")
            handles[hid] = child
            ext = Path(row["source_path"]).suffix.lower()
            if ext == ".sldasm":
                assemblies.append(row)
                if row["suppression"] == 0:
                    continue
                before = len(leaves)
                visit(child, (*path, row["instance"]), row["effective_visible"])
                if len(leaves) == before:
                    open_branches.append(hid)
                continue
            transform = optional(child, "Transform2", row["issues"])
            raw = optional(transform, "ArrayData", row["issues"]) if transform is not None else None
            raw = list(raw) if raw is not None else None
            matrix = np.eye(4)
            if raw and len(raw) == 16:
                matrix[:3, :3] = np.asarray(raw[:9]).reshape(3, 3).T * raw[12]
                matrix[:3, 3] = np.asarray(raw[9:12]) * 1000.0
            row["transform_local_to_assembly_mm"] = matrix.tolist() if raw and len(raw) == 16 else None
            row["world_box_mm"] = make_box(optional(child, "GetBox", row["issues"], False, False))
            leaves.append(row)

    visit(root)
    return assemblies, sorted(leaves, key=lambda r: r["id"]), open_branches, handles


def main():
    sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
    sys.stderr.reconfigure(encoding="utf-8")
    app, doc, launched, opened_by_us = open_r11_readonly()
    try:
        # Resolve lightweight components so GetBox/Transform2 are populated
        try:
            doc.ResolveAllLightWeightComponents(True)
        except Exception as exc:
            print(f"ResolveAllLightWeightComponents note: {exc}", flush=True)
        cfg = doc.ConfigurationManager.ActiveConfiguration
        root = cfg.GetRootComponent3(False)
        assemblies, leaves, open_branches, _ = scan_tree(root)
        OUTPUTS.mkdir(exist_ok=True)
        out = {
            "assembly": {
                "source_path": str(TARGET_ASM),
                "configuration": cfg.Name,
                "units": "mm",
            },
            "subassemblies": assemblies,
            "leaves": leaves,
            "open_branches": open_branches,
        }
        out_path = OUTPUTS / "r11_assembly_tree.json"
        out_path.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
        vis_leaves = [r for r in leaves if r["effective_visible"]]
        print(f"总装：{TARGET_ASM.name} [{cfg.Name}]", flush=True)
        print(f"子装配: {len(assemblies)}, 零件总数: {len(leaves)}, 可见零件: {len(vis_leaves)}, 未展开: {len(open_branches)}", flush=True)
        print("\n=== 子装配列表 ===")
        for a in assemblies:
            print(f"  [{a['effective_visible']}] {a['id']}  ({a['file_name']})")
        print("\n=== 可见零件按父装配汇总 ===")
        by_parent = Counter(r["parent_id"] for r in vis_leaves)
        for p, cnt in sorted(by_parent.items()):
            print(f"  {cnt:3d}  {p or '<ROOT>'}")
        print("\n=== 关键可见零件清单 (去重文件名) ===")
        by_file = Counter((r["parent_id"], r["file_name"]) for r in vis_leaves)
        for (p, fn), cnt in sorted(by_file.items()):
            print(f"  {cnt:3d}  [{p or 'ROOT'}]  {fn}")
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
