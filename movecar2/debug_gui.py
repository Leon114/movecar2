#!/usr/bin/env python3
"""
H7 麦轮 + H30 IMU + 塔吊(固定三托盘) + 视觉闭环 调试上位机
纯 Python 标准库 (tkinter + ctypes Win32 串口; 若已装 pyserial 则自动优先使用)
运行方式: python debug_gui.py
"""
import ctypes
from ctypes import wintypes
import io
import json
import math
import os
import queue
import re
import socket
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    from PIL import Image, ImageTk
except ImportError:
    Image = None
    ImageTk = None

try:
    import winreg
except ImportError:
    winreg = None

try:
    import serial as pyserial
    import serial.tools.list_ports as pyserial_list_ports
except ImportError:
    pyserial = None
    pyserial_list_ports = None


# =============================================================================
# Zero-Dependency Win32 Serial Wrapper (Fallback when pyserial is not installed)
# =============================================================================
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


class Win32Serial:
    def __init__(self, port: str, baudrate: int = 115200):
        self.kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self.kernel32.CreateFileW.restype = wintypes.HANDLE
        self.kernel32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
            ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
        ]
        self.kernel32.ReadFile.argtypes = [
            wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
        ]
        self.kernel32.WriteFile.argtypes = [
            wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
        ]
        self.kernel32.CloseHandle.argtypes = [wintypes.HANDLE]

        dev = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
        h = self.kernel32.CreateFileW(
            dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None
        )
        if h == INVALID_HANDLE_VALUE or h is None:
            err = ctypes.get_last_error()
            raise OSError(f"无法打开串口 {port} (Win32 error {err})")
        self.handle = h
        self.is_open = True
        self._lock = threading.Lock()

        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not self.kernel32.GetCommState(self.handle, ctypes.byref(dcb)):
            self.close()
            raise OSError("GetCommState 失败")
        dcb.BaudRate = baudrate
        dcb.ByteSize = 8
        dcb.Parity = 0      # NOPARITY
        dcb.StopBits = 0    # ONESTOPBIT
        dcb.fFlags = 0x0001 # fBinary=1, no flow control
        if not self.kernel32.SetCommState(self.handle, ctypes.byref(dcb)):
            self.close()
            raise OSError("SetCommState 失败")

        timeouts = COMMTIMEOUTS(
            ReadIntervalTimeout=0xFFFFFFFF,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=30,
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=500,
        )
        self.kernel32.SetCommTimeouts(self.handle, ctypes.byref(timeouts))
        self.kernel32.PurgeComm(self.handle, PURGE_RXCLEAR | PURGE_TXCLEAR)

    def read(self, size: int = 256) -> bytes:
        if not self.is_open:
            return b""
        buf = ctypes.create_string_buffer(size)
        n = wintypes.DWORD(0)
        ok = self.kernel32.ReadFile(self.handle, buf, size, ctypes.byref(n), None)
        if not ok:
            raise OSError(f"ReadFile 失败 (err {ctypes.get_last_error()})")
        return buf.raw[: n.value]

    def write(self, data: bytes) -> int:
        if not self.is_open:
            return 0
        with self._lock:
            n = wintypes.DWORD(0)
            ok = self.kernel32.WriteFile(
                self.handle, data, len(data), ctypes.byref(n), None
            )
            if not ok:
                raise OSError(f"WriteFile 失败 (err {ctypes.get_last_error()})")
            return n.value

    def close(self):
        if self.is_open:
            self.is_open = False
            try:
                self.kernel32.CloseHandle(self.handle)
            except Exception:
                pass


def list_serial_ports():
    if pyserial_list_ports is not None:
        return [p.device for p in pyserial_list_ports.comports()]
    ports = []
    if winreg is not None:
        try:
            key = winreg.OpenKey(
                winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM"
            )
            idx = 0
            while True:
                try:
                    _, val, _ = winreg.EnumValue(key, idx)
                    ports.append(val)
                    idx += 1
                except OSError:
                    break
            winreg.CloseKey(key)
        except OSError:
            pass
    return sorted(set(ports)) or ["COM3"]


def open_serial(port: str, baudrate: int):
    if pyserial is not None:
        return pyserial.Serial(port, baudrate, timeout=0.05, write_timeout=0.5)
    return Win32Serial(port, baudrate)


# =============================================================================
# Main Debug GUI Application
# =============================================================================
CUMT_COLOR_NAMES = {0: "无", 1: "红(1)", 2: "蓝(2)", 3: "绿(3)"}
CUMT_COLOR_HEX = {0: "#f1c40f", 1: "#e74c3c", 2: "#3498db", 3: "#2ecc71"}
CRANE_STATE_NAMES = {0: "IDLE", 1: "BUSY", 2: "HOMING", 3: "ERROR"}
ALIGN_STATUS_NAMES = {
    0: "IDLE", 1: "对准中", 2: "已收敛", 3: "超时", 4: "丢失", 5: "塔吊错", 6: "CAN错"
}


class RobotDebugGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("H7 工训赛调试上位机 — 麦轮 / H30 IMU / 塔吊(固定三托盘) / 视觉闭环")
        self.geometry("1180x820")
        self.minsize(1020, 720)

        self.ser = None
        self.rx_thread = None
        self.stop_event = threading.Event()
        self.rx_queue = queue.Queue()

        self.wifi_sock = None
        self.wifi_thread = None
        self.wifi_stop = threading.Event()
        self.wifi_queue = queue.Queue(maxsize=4)
        self.wifi_photo = None
        self.wifi_last_jpeg = None
        self.wifi_last_qr_locked = ""
        self.wifi_last_meta = None
        self.wifi_last_meta_t = 0.0

        # Tab 8: Full-Car Visual Closed-Loop Sim-to-Real Orchestrator
        self.fc_running = False
        self.fc_thread = None
        self.fc_stop_evt = threading.Event()
        self.fc_pause_evt = threading.Event()
        self.fc_step_evt = threading.Event()
        self.fc_ack_evt = threading.Event()
        self.fc_ack_line = ""
        self.fc_last_err = ""
        self.fc_steps = []
        self.fc_cur_pose = [150.0, 150.0, 0.0]  # [x_mm, y_mm, imu_yaw_deg]

        self.telem = {}
        self.telem_rx_t = 0.0
        self.yaw_hist = []
        self.gz_hist = []
        self.params = {}
        self.last_state = "DISARMED"

        self.flow_running = False
        self.flow_steps = []
        self.flow_idx = -1
        self.flow_phase = "IDLE"  # IDLE, WAIT_DWELL, RUN_MOTION
        self.flow_t0 = 0.0
        self.flow_step_t0 = 0.0
        self.flow_dwell_end = 0.0
        self.flow_saw_busy = False
        self.flow_last_err = ""
        self.flow_after_id = None

        # Tab 7: Tower Crane Interactive Endpoint & Range Measurement Wizard
        self.cr_test_running = False
        self.cr_test_auto = False
        self.cr_stages = []
        self.cr_stage_idx = 0
        self.cr_test_phase = "IDLE"  # IDLE, WAIT_MOTION, WAIT_DWELL
        self.cr_test_step_t0 = 0.0
        self.cr_test_dwell_end = 0.0
        self.cr_test_saw_busy = False
        self.cr_test_last_delta = 0.0
        self.cr_test_last_err = ""
        self.cr_test_after_id = None
        self.cr_env = {
            "yaw": [None, None],
            "r": [None, None],
            "z": [None, None],
            "claw": [None, None],
        }
        self.cr_endpoints = {}  # key -> {"value": float, "yaw": ..., "r": ..., "z": ..., "claw": ..., "time": ...}
        self.cr_prev_stage_vals = {}  # key -> float (loaded from crane_range_record.json + updated live)
        self.cr_marked_points = []
        base_dir = os.path.dirname(os.path.abspath(__file__))
        self.cr_record_path = os.path.join(base_dir, "crane_range_record.txt")
        self.cr_record_json_path = os.path.join(base_dir, "crane_range_record.json")
        self._load_prev_crane_records()

        self._build_ui()
        self._refresh_ports()
        self.bind("<Escape>", lambda e: self.emergency_stop())
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(40, self._poll_rx_queue)
        self.after(45, self._poll_wifi_queue)

    # -------------------------------------------------------------------------
    # UI Construction
    # -------------------------------------------------------------------------
    def _build_ui(self):
        # Top toolbar
        top = ttk.Frame(self, padding=6)
        top.pack(fill=tk.X)

        ttk.Label(top, text="串口:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar(value="COM3")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=10)
        self.port_combo.pack(side=tk.LEFT, padx=3)
        ttk.Button(top, text="刷新", width=5, command=self._refresh_ports).pack(side=tk.LEFT, padx=2)

        ttk.Label(top, text="波特率:").pack(side=tk.LEFT, padx=(6, 0))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(
            top, textvariable=self.baud_var, values=["115200", "460800"], width=8
        ).pack(side=tk.LEFT, padx=3)

        self.conn_btn = ttk.Button(top, text="连接", width=8, command=self._toggle_connect)
        self.conn_btn.pack(side=tk.LEFT, padx=4)

        ttk.Button(top, text="PING", width=6, command=lambda: self.send_cmd("PING")).pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="解锁 ARM", width=9, command=lambda: self.send_cmd("ARM")).pack(side=tk.LEFT, padx=2)

        self.stop_btn = tk.Button(
            top, text="急停 STOP (!)", bg="#c0392b", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), width=13,
            command=self.emergency_stop,
        )
        self.stop_btn.pack(side=tk.LEFT, padx=6)

        self.telem_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            top, text="遥测流(10Hz)", variable=self.telem_var, command=self._toggle_telem
        ).pack(side=tk.LEFT, padx=6)

        # Live status badges
        self.badge_state = tk.Label(top, text="未连接", bg="#7f8c8d", fg="white", padx=8, pady=2)
        self.badge_state.pack(side=tk.RIGHT, padx=3)
        self.badge_crane = tk.Label(top, text="塔吊:--", bg="#34495e", fg="white", padx=8, pady=2)
        self.badge_crane.pack(side=tk.RIGHT, padx=3)
        self.badge_vis = tk.Label(top, text="视觉:--", bg="#34495e", fg="white", padx=8, pady=2)
        self.badge_vis.pack(side=tk.RIGHT, padx=3)
        self.badge_imu = tk.Label(top, text="IMU:--", bg="#34495e", fg="white", padx=8, pady=2)
        self.badge_imu.pack(side=tk.RIGHT, padx=3)

        # Notebook tabs
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill=tk.BOTH, expand=True, padx=6, pady=4)

        self._build_tab_chassis()
        self._build_tab_crane()
        self._build_tab_vision()
        self._build_tab_params()
        self._build_tab_jetson_wifi()
        self._build_tab_comp_flow()
        self._build_tab_crane_range_test()
        self._build_tab_full_sim2real()

        # Bottom serial terminal
        term = ttk.LabelFrame(self, text="串口交互终端 (ESC 随时急停)", padding=4)
        term.pack(fill=tk.X, padx=6, pady=(0, 6))

        self.log_text = tk.Text(term, height=8, font=("Consolas", 9), state=tk.DISABLED)
        self.log_text.pack(fill=tk.X, expand=True)
        self.log_text.tag_configure("tx", foreground="#2980b9")
        self.log_text.tag_configure("err", foreground="#c0392b")
        self.log_text.tag_configure("ok", foreground="#27ae60")

        cmd_row = ttk.Frame(term)
        cmd_row.pack(fill=tk.X, pady=(4, 0))
        self.raw_cmd_var = tk.StringVar()
        ent = ttk.Entry(cmd_row, textvariable=self.raw_cmd_var)
        ent.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ent.bind("<Return>", lambda e: self._send_raw_entry())
        ttk.Button(cmd_row, text="发送", width=8, command=self._send_raw_entry).pack(side=tk.LEFT, padx=4)
        ttk.Button(cmd_row, text="清屏", width=6, command=self._clear_log).pack(side=tk.LEFT)

    # ---------------- Tab 1: Chassis & IMU ----------------
    def _build_tab_chassis(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="1. 底盘与 IMU 闭环")

        left = ttk.Frame(tab)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))

        # Motion settings
        cfg = ttk.LabelFrame(left, text="移动参数", padding=8)
        cfg.pack(fill=tk.X, pady=(0, 8))
        self.move_cl_var = tk.BooleanVar(value=True)
        ttk.Radiobutton(cfg, text="IMU 航向闭环 (MOVEC)", variable=self.move_cl_var, value=True).grid(row=0, column=0, columnspan=2, sticky=tk.W)
        ttk.Radiobutton(cfg, text="开环固定脉冲 (MOVE)", variable=self.move_cl_var, value=False).grid(row=1, column=0, columnspan=2, sticky=tk.W)

        ttk.Label(cfg, text="速度 (mm/s):").grid(row=2, column=0, sticky=tk.W, pady=3)
        self.spd_var = tk.StringVar(value="40")
        ttk.Entry(cfg, textvariable=self.spd_var, width=8).grid(row=2, column=1, sticky=tk.W)

        ttk.Label(cfg, text="距离 (mm):").grid(row=3, column=0, sticky=tk.W, pady=3)
        self.dist_var = tk.StringVar(value="100")
        ttk.Entry(cfg, textvariable=self.dist_var, width=8).grid(row=3, column=1, sticky=tk.W)

        # 8-way compass pad
        pad = ttk.LabelFrame(left, text="八方向控制", padding=8)
        pad.pack(fill=tk.X, pady=(0, 8))
        dirs = [
            ("WA ↖", "WA"), ("W ↑", "W"), ("WD ↗", "WD"),
            ("A ←", "A"),   ("STOP", None), ("D →", "D"),
            ("SA ↙", "SA"), ("S ↓", "S"), ("SD ↘", "SD"),
        ]
        for i, (lbl, key) in enumerate(dirs):
            r, c = divmod(i, 3)
            if key is None:
                tk.Button(pad, text=lbl, bg="#c0392b", fg="white", width=9, height=2,
                          command=self.emergency_stop).grid(row=r, column=c, padx=3, pady=3)
            else:
                ttk.Button(pad, text=lbl, width=9,
                           command=lambda k=key: self._send_move(k)).grid(row=r, column=c, padx=3, pady=3, ipady=6)

        # IMU & Turn controls
        imu_box = ttk.LabelFrame(left, text="H30 IMU 航向控制", padding=8)
        imu_box.pack(fill=tk.X)
        row1 = ttk.Frame(imu_box)
        row1.pack(fill=tk.X, pady=2)
        ttk.Button(row1, text="航向归零 (ZERO)", command=lambda: self.send_cmd("IMU ZERO")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row1, text="IMU 详情", command=lambda: self.send_cmd("IMU INFO")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row1, text="蜂鸣测试", command=lambda: self.send_cmd("BEEP 100")).pack(side=tk.LEFT, padx=2)

        row2 = ttk.Frame(imu_box)
        row2.pack(fill=tk.X, pady=4)
        for ang in (-90, 0, 90, 180):
            ttk.Button(row2, text=f"转 {ang}°", width=7,
                       command=lambda a=ang: self.send_cmd(f"TURN {a}")).pack(side=tk.LEFT, padx=2)

        row3 = ttk.Frame(imu_box)
        row3.pack(fill=tk.X, pady=2)
        ttk.Label(row3, text="自定义转角(°):").pack(side=tk.LEFT)
        self.turn_var = tk.StringVar(value="45")
        ttk.Entry(row3, textvariable=self.turn_var, width=7).pack(side=tk.LEFT, padx=3)
        ttk.Button(row3, text="执行 TURN", command=lambda: self.send_cmd(f"TURN {self.turn_var.get()}")).pack(side=tk.LEFT, padx=2)

        # Right: Live IMU Oscilloscope
        right = ttk.LabelFrame(tab, text="H30 实时航向曲线 (蓝: Yaw ° | 橙: Gyro Gz °/s)", padding=8)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.imu_readout = ttk.Label(
            right, text="Yaw: --.--°   |   Gz: --.-- °/s   |   状态: --",
            font=("Consolas", 12, "bold"),
        )
        self.imu_readout.pack(anchor=tk.W, pady=(0, 6))

        self.imu_canvas = tk.Canvas(right, bg="#1e1e2e", height=360)
        self.imu_canvas.pack(fill=tk.BOTH, expand=True)

    # ---------------- Tab 2: Tower Crane & Fixed 3 Trays ----------------
    def _build_tab_crane(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="2. 塔吊与固定三托盘")

        top_info = ttk.Frame(tab)
        top_info.pack(fill=tk.X, pady=(0, 8))
        self.crane_readout = ttk.Label(
            top_info, text="塔吊状态: --  |  Yaw: --°  R: -- mm  Z: -- mm  爪子: -- us",
            font=("Consolas", 11, "bold"),
        )
        self.crane_readout.pack(side=tk.LEFT)
        ttk.Button(top_info, text="塔吊停止", command=lambda: self.send_cmd("CRANE STOP")).pack(side=tk.RIGHT, padx=3)
        ttk.Button(top_info, text="解除堵转 (0x0E)", command=lambda: self.send_cmd("CRANE UNSTALL")).pack(side=tk.RIGHT, padx=3)
        ttk.Button(top_info, text="当前设零 (ZERO)", command=lambda: self.send_cmd("CRANE ZERO")).pack(side=tk.RIGHT, padx=3)
        ttk.Button(top_info, text="三轴碰撞回零 (HOME)", command=lambda: self.send_cmd("CRANE HOME")).pack(side=tk.RIGHT, padx=3)

        cols = ttk.Frame(tab)
        cols.pack(fill=tk.BOTH, expand=True)

        # Column 1: Manual XYZ & Claw
        c1 = ttk.LabelFrame(cols, text="单轴/圆柱坐标与手爪调试 (ID5=旋转, ID6=伸缩, ID7=升降 + U23 爪)", padding=8)
        c1.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        self.cy_var = tk.StringVar(value="0")
        self.cr_var = tk.StringVar(value="0")
        self.cz_var = tk.StringVar(value="-60")
        for idx, (lbl, var, rng) in enumerate([
            ("5号 旋转 Yaw (°):", self.cy_var, "(实测安全限位: -280 ~ +115°, 0=抵托盘对角)"),
            ("6号 伸缩 R (mm):", self.cr_var, "(实测限位: 0 ~ 142 mm, 0=前第2凹陷)"),
            ("7号 升降 Z (mm, 0=抵托盘):", self.cz_var, "(实测: -64软顶[-60安全位] ~ +95底, R<68限≤+38)"),
        ]):
            ttk.Label(c1, text=lbl).grid(row=idx, column=0, sticky=tk.W, pady=1)
            ent_f = ttk.Frame(c1)
            ent_f.grid(row=idx, column=1, sticky=tk.W, padx=4)
            ttk.Entry(ent_f, textvariable=var, width=9).pack(side=tk.LEFT)
            ttk.Label(ent_f, text=rng, foreground="#2980b9", font=("Microsoft YaHei UI", 8)).pack(side=tk.LEFT, padx=4)

        btn_r = ttk.Frame(c1)
        btn_r.grid(row=3, column=0, columnspan=2, pady=3, sticky=tk.W)
        ttk.Button(btn_r, text="安全移动 (先抬Z+Yaw消隙)", command=self._tab2_crane_goto_ccw).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_r, text="绝对直达 (DIRECT)", command=lambda: self.send_cmd(f"CRANE DIRECT {self.cy_var.get()} {self.cr_var.get()} {self.cz_var.get()}")).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_r, text="填入实时位置", command=self._sync_crane_from_telem).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_r, text="🏠 安全回零(0,0,0)", command=self._safe_return_crane_zero).pack(side=tk.LEFT, padx=3)

        # 8-button single-axis RELATIVE step jog + live 3-motor position readout beside it
        jog_wrap = ttk.Frame(c1)
        jog_wrap.grid(row=4, column=0, columnspan=2, sticky=tk.EW, pady=3)

        jog_box = ttk.LabelFrame(jog_wrap, text="单轴相对点动与手爪 (按下即动 · 仅动单轴)", padding=5)
        jog_box.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))

        self.step_yaw_var = tk.StringVar(value="30")
        self.step_r_var = tk.StringVar(value="4")
        self.step_z_var = tk.StringVar(value="4.7")
        self.step_claw_var = tk.StringVar(value="50")

        ttk.Label(jog_box, text="控制轴", font=("Microsoft YaHei UI", 8, "bold")).grid(row=0, column=0, sticky=tk.W, padx=2)
        ttk.Label(jog_box, text="步长", font=("Microsoft YaHei UI", 8, "bold")).grid(row=0, column=1, padx=2)
        ttk.Label(jog_box, text="负方向 (-)", font=("Microsoft YaHei UI", 8, "bold")).grid(row=0, column=2, padx=2)
        ttk.Label(jog_box, text="正方向 (+)", font=("Microsoft YaHei UI", 8, "bold")).grid(row=0, column=3, padx=2)

        jog_rows = [
            ("5号 Yaw(°):", self.step_yaw_var, "Yaw - ↺", "Yaw + ↻", "yaw"),
            ("6号 R(mm):",  self.step_r_var,   "R - 缩回",  "R + 伸出",  "r"),
            ("7号 Z(mm):",  self.step_z_var,   "Z - 上升↑", "Z + 下降↓", "z"),
            ("夹爪 PWM:",   self.step_claw_var,"爪 - 夹紧", "爪 + 张开", "claw"),
        ]
        for r_idx, (ax_lbl, step_var, neg_txt, pos_txt, ax_key) in enumerate(jog_rows, 1):
            ttk.Label(jog_box, text=ax_lbl).grid(row=r_idx, column=0, sticky=tk.W, padx=2, pady=2)
            ttk.Entry(jog_box, textvariable=step_var, width=5, justify=tk.CENTER).grid(row=r_idx, column=1, padx=3, pady=2)
            ttk.Button(
                jog_box, text=neg_txt, width=9,
                command=lambda k=ax_key: self._jog_crane_axis(k, -1),
            ).grid(row=r_idx, column=2, padx=2, pady=2, ipady=2)
            ttk.Button(
                jog_box, text=pos_txt, width=9,
                command=lambda k=ax_key: self._jog_crane_axis(k, +1),
            ).grid(row=r_idx, column=3, padx=2, pady=2, ipady=2)

        tk.Button(
            jog_box, text="塔吊\nSTOP", bg="#c0392b", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), width=6,
            command=lambda: self.send_cmd("CRANE STOP"),
        ).grid(row=1, column=4, rowspan=4, sticky=tk.NS, padx=(4, 2), pady=2)

        ttk.Label(
            jog_box,
            text="提醒: 电机点动采用「相对当前位置移动 (CRANE REL)」，按下即只动该号电机\n"
                 "（无需先回零、不影响另两轴）；需先解锁 ARM，夹爪随时可直接点动。",
            foreground="#d35400",
            font=("Microsoft YaHei UI", 8),
            justify=tk.LEFT,
            wraplength=390,
        ).grid(row=5, column=0, columnspan=5, sticky=tk.W, pady=(3, 0))

        pos_box = ttk.LabelFrame(jog_wrap, text="3电机实时位置 & 活动范围 (0x36)", padding=6)
        pos_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.crane_pos_yaw_lbl = ttk.Label(pos_box, text="5号 Yaw: -- °\n范围 -280~+115° [未回读]", font=("Consolas", 9, "bold"), foreground="#7f8c8d")
        self.crane_pos_yaw_lbl.pack(anchor=tk.W, pady=(2, 4))
        self.crane_pos_r_lbl = ttk.Label(pos_box, text="6号 伸缩R: -- mm\n范围 0~142 mm [未回读]", font=("Consolas", 9, "bold"), foreground="#7f8c8d")
        self.crane_pos_r_lbl.pack(anchor=tk.W, pady=4)
        self.crane_pos_z_lbl = ttk.Label(pos_box, text="7号 升降Z: -- mm\n范围 -64~+95 mm [未回读]", font=("Consolas", 9, "bold"), foreground="#7f8c8d")
        self.crane_pos_z_lbl.pack(anchor=tk.W, pady=4)
        self.crane_pos_claw_lbl = ttk.Label(pos_box, text="U23 夹爪: -- us (1479~2100)", font=("Consolas", 9), foreground="#2c3e50")
        self.crane_pos_claw_lbl.pack(anchor=tk.W, pady=(4, 2))
        self.crane_tab2_env_lbl = ttk.Label(
            pos_box, text="自动记录跨度: 移动后自动统计",
            font=("Microsoft YaHei UI", 8), foreground="#2980b9", justify=tk.LEFT,
        )
        self.crane_tab2_env_lbl.pack(anchor=tk.W, pady=(2, 2))
        t2_rec = ttk.Frame(pos_box)
        t2_rec.pack(fill=tk.X, pady=(2, 0))
        ttk.Button(t2_rec, text="📌 记当前点", width=10, command=lambda: self._mark_crane_point("Tab2点动标记")).pack(side=tk.LEFT, padx=(0, 3))
        ttk.Button(t2_rec, text="清包络", width=7, command=self._reset_crane_env).pack(side=tk.LEFT)

        # Editable R11 Soft Travel Limits for Safe Jog Testing
        lim_box = ttk.LabelFrame(c1, text="塔吊活动范围与点动软限位 (R11 实测行程，防点动撞限位)", padding=5)
        lim_box.grid(row=5, column=0, columnspan=2, sticky=tk.EW, pady=(2, 4))

        self.jog_limit_en_var = tk.BooleanVar(value=True)
        lim_hdr = ttk.Frame(lim_box)
        lim_hdr.grid(row=0, column=0, columnspan=6, sticky=tk.EW, pady=(0, 3))
        ttk.Checkbutton(
            lim_hdr,
            text="启用点动软限位保护 (超限自动裁剪步长/拦截，需先点「当前设零 ZERO」对齐零点)",
            variable=self.jog_limit_en_var,
        ).pack(side=tk.LEFT)
        ttk.Button(lim_hdr, text="恢复R11默认", width=11, command=self._reset_crane_limits).pack(side=tk.RIGHT, padx=2)

        self.lim_yaw_min = tk.StringVar(value="-280")
        self.lim_yaw_max = tk.StringVar(value="115")
        self.lim_r_min = tk.StringVar(value="0")
        self.lim_r_max = tk.StringVar(value="142")
        self.lim_z_min = tk.StringVar(value="-64")
        self.lim_z_max = tk.StringVar(value="95")
        self.lim_claw_min = tk.StringVar(value="1479")
        self.lim_claw_max = tk.StringVar(value="2100")

        lim_specs = [
            ("5号 Yaw(°):", self.lim_yaw_min, self.lim_yaw_max, "实测 -285~+120.3°(正向线束限位)，锁 -280~+115°；Z>-15禁转"),
            ("6号 R(mm):",  self.lim_r_min,   self.lim_r_max,   "实测 0~142mm (蓝齿轮对前第2凹陷/2.5齿为0，94.25mm/圈)"),
            ("7号 Z(mm):",  self.lim_z_min,   self.lim_z_max,   "-64软顶(距-68近极限留4mm), -60安全位, R<68限Z≤+38防压底盘"),
            ("夹爪(us):",   self.lim_claw_min, self.lim_claw_max, "ZP25S 实测 1479=完全夹紧(留1mm) ~ 2100=完全张开(180°)"),
        ]
        for r_i, (lbl_t, vmin, vmax, tip) in enumerate(lim_specs, start=1):
            ttk.Label(lim_box, text=lbl_t).grid(row=r_i, column=0, sticky=tk.W, padx=2, pady=1)
            ttk.Entry(lim_box, textvariable=vmin, width=6, justify=tk.CENTER).grid(row=r_i, column=1, padx=2, pady=1)
            ttk.Label(lim_box, text="~").grid(row=r_i, column=2, padx=1)
            ttk.Entry(lim_box, textvariable=vmax, width=6, justify=tk.CENTER).grid(row=r_i, column=3, padx=2, pady=1)
            ttk.Label(lim_box, text=tip, foreground="#7f8c8d", font=("Microsoft YaHei UI", 8)).grid(
                row=r_i, column=4, columnspan=2, sticky=tk.W, padx=(6, 2)
            )

        ttk.Separator(c1, orient=tk.HORIZONTAL).grid(row=6, column=0, columnspan=2, sticky=tk.EW, pady=3)
        ttk.Label(c1, text="夹爪舵机 PWM (ZP25S 实测 1479–2100 us, U23 PF9):").grid(row=7, column=0, columnspan=2, sticky=tk.W)
        self.claw_var = tk.IntVar(value=1480)
        scale = ttk.Scale(c1, from_=500, to=2500, variable=self.claw_var, orient=tk.HORIZONTAL, length=260,
                          command=lambda v: self.claw_lbl.config(text=f"{int(float(v))} us"))
        scale.grid(row=8, column=0, columnspan=2, sticky=tk.EW, pady=2)
        self.claw_lbl = ttk.Label(c1, text="1480 us")
        self.claw_lbl.grid(row=9, column=0, sticky=tk.W)
        ttk.Button(c1, text="下发舵机脉宽", command=lambda: self.send_cmd(f"CRANE CLAW {int(self.claw_var.get())}")).grid(row=9, column=1, sticky=tk.E)

        claw_presets = ttk.Frame(c1)
        claw_presets.grid(row=10, column=0, columnspan=2, pady=3, sticky=tk.W)
        for name, us in [("夹紧(1480)", 1480), ("托盘(1690)", 1690), ("地面(1800)", 1800), ("转盘(1940)", 1940), ("大张(2080)", 2080)]:
            ttk.Button(claw_presets, text=name, width=9,
                       command=lambda u=us: (self.claw_var.set(u), self.claw_lbl.config(text=f"{u} us"), self.send_cmd(f"CRANE CLAW {u}"))).pack(side=tk.LEFT, padx=2)

        # Column 2: Fixed 3 Trays, Rings & Compound Pick/Place Macros
        c2 = ttk.LabelFrame(cols, text="固定三托盘 / 地面三圆环 / 一键抓放动作测试", padding=8)
        c2.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        ttk.Label(c2, text="定位到固定托盘 (车体固定三槽位):").pack(anchor=tk.W)
        tr_row = ttk.Frame(c2)
        tr_row.pack(fill=tk.X, pady=4)
        for t in (1, 2, 3):
            ttk.Button(tr_row, text=f"托盘 {t} (悬停)", command=lambda s=t: self.send_cmd(f"CRANE TRAY {s} 0")).pack(side=tk.LEFT, padx=2)
            ttk.Button(tr_row, text=f"托盘 {t} (下探)", command=lambda s=t: self.send_cmd(f"CRANE TRAY {s} 1")).pack(side=tk.LEFT, padx=2)

        ttk.Label(c2, text="定位到地面三圆环 (面向区域左→右 1/2/3 环):").pack(anchor=tk.W, pady=(8, 0))
        self.stack_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(c2, text="码垛高度 (+70 mm 上层)", variable=self.stack_var).pack(anchor=tk.W)
        rg_row = ttk.Frame(c2)
        rg_row.pack(fill=tk.X, pady=4)
        for r in (1, 2, 3):
            ttk.Button(rg_row, text=f"环 {r} (悬停)", command=lambda i=r: self.send_cmd(f"CRANE RING {i} {int(self.stack_var.get())} 0")).pack(side=tk.LEFT, padx=2)
            ttk.Button(rg_row, text=f"环 {r} (下探)", command=lambda i=r: self.send_cmd(f"CRANE RING {i} {int(self.stack_var.get())} 1")).pack(side=tk.LEFT, padx=2)

        ttk.Label(c2, text="视觉观测姿态 (自动张开爪子避开视野):").pack(anchor=tk.W, pady=(8, 0))
        in_row = ttk.Frame(c2)
        in_row.pack(fill=tk.X, pady=4)
        for stg, name in [(0, "粗对准高姿"), (1, "精对准低姿"), (2, "码垛高姿"), (3, "转盘观测")]:
            ttk.Button(in_row, text=name, command=lambda s=stg: self.send_cmd(f"CRANE INSPECT {s}")).pack(side=tk.LEFT, padx=3)

        ttk.Separator(c2, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=8)
        ttk.Label(c2, text="复合抓取/放置序列测试:").pack(anchor=tk.W)
        mac = ttk.Frame(c2)
        mac.pack(fill=tk.X, pady=4)
        ttk.Label(mac, text="环号(1-3):").pack(side=tk.LEFT)
        self.mac_ring = tk.StringVar(value="2")
        ttk.Combobox(mac, textvariable=self.mac_ring, values=["1", "2", "3"], width=4).pack(side=tk.LEFT, padx=3)
        ttk.Label(mac, text="固定托盘(1-3):").pack(side=tk.LEFT)
        self.mac_tray = tk.StringVar(value="1")
        ttk.Combobox(mac, textvariable=self.mac_tray, values=["1", "2", "3"], width=4).pack(side=tk.LEFT, padx=3)

        mac_btns = ttk.Frame(c2)
        mac_btns.pack(fill=tk.X, pady=6)
        ttk.Button(mac_btns, text="从环抓取 → 放托盘", command=lambda: self.send_cmd(f"CRANE PICK {self.mac_ring.get()} {self.mac_tray.get()} {int(self.stack_var.get())}")).pack(side=tk.LEFT, padx=3)
        ttk.Button(mac_btns, text="从托盘取 → 放到环", command=lambda: self.send_cmd(f"CRANE PLACE {self.mac_tray.get()} {self.mac_ring.get()} {int(self.stack_var.get())}")).pack(side=tk.LEFT, padx=3)
        ttk.Button(mac_btns, text="从转盘抓 → 放托盘", command=lambda: self.send_cmd(f"CRANE PICKT {self.mac_tray.get()}")).pack(side=tk.LEFT, padx=3)

        # R11 Measured Workspace Reference Card
        ref_box = ttk.LabelFrame(c2, text="R11 塔吊实测活动范围与工位点位参考 (点动测试对照)", padding=6)
        ref_box.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        ref_txt = (
            "【发车零点 & 实测标定传动比 (已固化至 STM32 固件)】\n"
            "  • 发车/设零姿态: Yaw=0° (左前对角) | R=0 mm (蓝轮对前第2凹陷/2.5齿) | Z=0 mm (指底轻抵托盘口) | 闭爪(1480 us)\n"
            "  • 三轴实测传动比: 5号 Yaw = 3.0 (3:1) | 6号 R = 94.25 mm/圈 (M1.5 20齿) | 7号 Z = 40.5 mm/圈 (两点尺测拟合)\n"
            "【实车活动范围 & 防撞保护】\n"
            "  • 5号 Yaw 旋转:  安全软限位 -280° ~ +115° (实测 -285.0°~+120.3°正向线束约束；托盘1/2/3=+51.2°/+19.3°/-12.8°；全前绕工位 -198°~-124°)\n"
            "  • 6号 R   伸缩:  0 ~ 142 mm (实测 0~142.0 mm；托盘 6.8 mm，圆环 71.6/104/128 mm，转盘 S1/S3≈66/121 mm)\n"
            "  • 7号 Z   升降:  -64 ~ +95 mm (-64软顶[离-68近极限留4mm], -60安全抬升[+5mm越过托盘物块]；球梯55mm=-36托/-38转/+52地；R<68限≤+38防压底盘)\n"
            "  • U23 夹爪(ZP25S): 1479 us(完全夹紧/留1mm) ~ 2100 us(完全张开180°)；撞限位锁死可直接点「解除堵转 (0x0E)」免断电恢复！"
        )
        ttk.Label(
            ref_box, text=ref_txt, font=("Microsoft YaHei UI", 8),
            foreground="#2c3e50", justify=tk.LEFT, wraplength=540,
        ).pack(anchor=tk.W)

    # ---------------- Tab 3: Vision Closed-Loop & Task Code ----------------
    def _build_tab_vision(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="3. 视觉定位闭环与任务码")

        left = ttk.LabelFrame(tab, text="320×240 视觉坐标靶面 (点击画面可注入模拟坐标 VIS SIM)", padding=6)
        left.pack(side=tk.LEFT, fill=tk.BOTH, padx=(0, 8))

        self.vis_canvas = tk.Canvas(left, width=480, height=360, bg="#111827")
        self.vis_canvas.pack()
        self.vis_canvas.bind("<Button-1>", self._on_vis_canvas_click)

        self.vis_info_lbl = ttk.Label(left, text="视觉: 无数据 | 目标: (160, 120) | 偏角 dy: 0 px", font=("Consolas", 10))
        self.vis_info_lbl.pack(anchor=tk.W, pady=4)

        sim_row = ttk.Frame(left)
        sim_row.pack(fill=tk.X)
        ttk.Label(sim_row, text="模拟模式:").pack(side=tk.LEFT)
        self.sim_mode = tk.StringVar(value="3")
        ttk.Combobox(sim_row, textvariable=self.sim_mode, values=["2", "3", "8"], width=4).pack(side=tk.LEFT, padx=2)
        ttk.Label(sim_row, text="模拟 dy:").pack(side=tk.LEFT)
        self.sim_dy = tk.StringVar(value="0")
        ttk.Entry(sim_row, textvariable=self.sim_dy, width=5).pack(side=tk.LEFT, padx=2)
        ttk.Label(sim_row, text="颜色(1红2蓝3绿):").pack(side=tk.LEFT)
        self.sim_col = tk.StringVar(value="1")
        ttk.Combobox(sim_row, textvariable=self.sim_col, values=["1", "2", "3"], width=4).pack(side=tk.LEFT, padx=2)

        right = ttk.Frame(tab)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Vision alignment control
        al_box = ttk.LabelFrame(right, text="视觉闭环对准控制 (USART3 U9: PB10/PB11)", padding=8)
        al_box.pack(fill=tk.X, pady=(0, 8))

        r1 = ttk.Frame(al_box)
        r1.pack(fill=tk.X, pady=3)
        ttk.Label(r1, text="目标颜色(CUMT 1红/2蓝/3绿):").pack(side=tk.LEFT)
        self.vis_col_var = tk.StringVar(value="1")
        ttk.Combobox(r1, textvariable=self.vis_col_var, values=["1", "2", "3"], width=4).pack(side=tk.LEFT, padx=3)
        ttk.Label(r1, text="收敛后锚定IMU角度(选填):").pack(side=tk.LEFT, padx=(6, 0))
        self.vis_anchor_var = tk.StringVar(value="")
        ttk.Entry(r1, textvariable=self.vis_anchor_var, width=6).pack(side=tk.LEFT, padx=3)

        r2 = ttk.Frame(al_box)
        r2.pack(fill=tk.X, pady=4)
        ttk.Button(r2, text="双阶段色环对准 (RING)", command=lambda: self._start_vis_align("RING")).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="码垛对准 (STACK)", command=lambda: self._start_vis_align("STACK")).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="单物料 (MAT)", command=lambda: self._start_vis_align("MAT")).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="转盘驻停 (TURN)", command=lambda: self._start_vis_align("TURN")).pack(side=tk.LEFT, padx=2)
        ttk.Button(r2, text="停止对准", command=lambda: self.send_cmd("VIS STOP")).pack(side=tk.LEFT, padx=4)

        r3 = ttk.Frame(al_box)
        r3.pack(fill=tk.X, pady=4)
        ttk.Label(r3, text="仅切换视觉模式:").pack(side=tk.LEFT)
        for lbl, u in [("空闲", 0), ("转盘", 1), ("单色", 2), ("三色环", 3), ("三物料", 8), ("扫码", 9)]:
            ttk.Button(r3, text=lbl, width=6,
                       command=lambda m=u: self.send_cmd(f"VIS MODE {m} {self.vis_col_var.get() if m == 2 else 0}")).pack(side=tk.LEFT, padx=2)

        # Camera Bracket Offset Compensation (Top-Down View)
        cam_box = ttk.LabelFrame(right, text="下视相机打印件偏置补偿 (俯视视角 · 相对夹爪中心)", padding=8)
        cam_box.pack(fill=tk.X, pady=(0, 8))

        cr1 = ttk.Frame(cam_box)
        cr1.pack(fill=tk.X, pady=2)
        ttk.Label(cr1, text="相机右偏(+右/-左, mm):").pack(side=tk.LEFT)
        self.cam_off_r_var = tk.StringVar(value="6.5")
        ttk.Entry(cr1, textvariable=self.cam_off_r_var, width=6, justify=tk.CENTER).pack(side=tk.LEFT, padx=(3, 10))
        ttk.Label(cr1, text="相机前偏(+伸出/-缩回, mm):").pack(side=tk.LEFT)
        self.cam_off_f_var = tk.StringVar(value="5.0")
        ttk.Entry(cr1, textvariable=self.cam_off_f_var, width=6, justify=tk.CENTER).pack(side=tk.LEFT, padx=(3, 8))
        ttk.Button(cr1, text="下发偏置 (PARAM SET)", command=self._send_cam_offset).pack(side=tk.LEFT, padx=2)

        cr2 = ttk.Frame(cam_box)
        cr2.pack(fill=tk.X, pady=2)
        ttk.Button(cr2, text="换算并应用到 320×240 像素靶心", command=self._apply_cam_offset_to_px).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Button(cr2, text="恢复默认 (右偏3.5mm)", command=self._reset_cam_offset).pack(side=tk.LEFT, padx=2)

        self.cam_off_hint = ttk.Label(
            cam_box, text="", justify=tk.LEFT, font=("Consolas", 8), foreground="#2980b9"
        )
        self.cam_off_hint.pack(anchor=tk.W, pady=(3, 0))
        self._update_cam_offset_hint()

        # CUMT 12-digit Task Code
        tk_box = ttk.LabelFrame(right, text="校赛 12 位任务码 (1=红 2=蓝 3=绿)", padding=8)
        tk_box.pack(fill=tk.X)
        tr = ttk.Frame(tk_box)
        tr.pack(fill=tk.X, pady=3)
        self.task_var = tk.StringVar(value="132+231+213+132")
        ttk.Entry(tr, textvariable=self.task_var, width=20, font=("Consolas", 11)).pack(side=tk.LEFT, padx=3)
        ttk.Button(tr, text="下发任务码", command=self._send_task_code).pack(side=tk.LEFT, padx=3)
        ttk.Button(tr, text="查询当前任务码", command=lambda: self.send_cmd("TASK SHOW")).pack(side=tk.LEFT, padx=3)

        self.task_desc = ttk.Label(tk_box, text="", justify=tk.LEFT, font=("Microsoft YaHei UI", 9))
        self.task_desc.pack(anchor=tk.W, pady=4)
        self._update_task_preview()

    # ---------------- Tab 4: Live Parameter Tuning ----------------
    def _build_tab_params(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="4. 在线调参面板")

        bar = ttk.Frame(tab)
        bar.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(bar, text="读取全部参数 (PARAM LIST)", command=lambda: self.send_cmd("PARAM LIST")).pack(side=tk.LEFT, padx=3)
        ttk.Button(bar, text="恢复默认 (PARAM RESET)", command=self._reset_params).pack(side=tk.LEFT, padx=3)
        ttk.Button(bar, text="导出为 C 宏备份", command=self._export_params).pack(side=tk.LEFT, padx=3)

        ttk.Label(bar, text="参数名:").pack(side=tk.LEFT, padx=(16, 2))
        self.p_name_var = tk.StringVar()
        ttk.Entry(bar, textvariable=self.p_name_var, width=18).pack(side=tk.LEFT, padx=2)
        ttk.Label(bar, text="新值:").pack(side=tk.LEFT, padx=(6, 2))
        self.p_val_var = tk.StringVar()
        val_ent = ttk.Entry(bar, textvariable=self.p_val_var, width=10)
        val_ent.pack(side=tk.LEFT, padx=2)
        val_ent.bind("<Return>", lambda e: self._apply_param())
        ttk.Button(bar, text="立即下发 (SET)", command=self._apply_param).pack(side=tk.LEFT, padx=4)

        cols = ("name", "value")
        self.param_tree = ttk.Treeview(tab, columns=cols, show="headings", height=18)
        self.param_tree.heading("name", text="参数名称")
        self.param_tree.heading("value", text="当前数值")
        self.param_tree.column("name", width=260)
        self.param_tree.column("value", width=160)
        sb = ttk.Scrollbar(tab, orient=tk.VERTICAL, command=self.param_tree.yview)
        self.param_tree.configure(yscrollcommand=sb.set)
        self.param_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.LEFT, fill=tk.Y)
        self.param_tree.bind("<<TreeviewSelect>>", self._on_param_select)

    # ---------------- Tab 5: Jetson Wi-Fi Video & Result Monitor ----------------
    def _build_tab_jetson_wifi(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="5. Jetson 无线图传与识别监控")

        bar = ttk.Frame(tab)
        bar.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(bar, text="Jetson 无线IP:").pack(side=tk.LEFT)
        self.wifi_host_var = tk.StringVar(value="192.168.137.100")
        ttk.Entry(bar, textvariable=self.wifi_host_var, width=16).pack(side=tk.LEFT, padx=3)
        ttk.Label(bar, text="端口:").pack(side=tk.LEFT)
        self.wifi_port_var = tk.StringVar(value="9200")
        ttk.Entry(bar, textvariable=self.wifi_port_var, width=6).pack(side=tk.LEFT, padx=3)

        self.wifi_conn_btn = ttk.Button(bar, text="连接图传", width=9, command=self._toggle_wifi)
        self.wifi_conn_btn.pack(side=tk.LEFT, padx=4)

        ttk.Label(bar, text="画面源:").pack(side=tk.LEFT, padx=(10, 2))
        self.wifi_src_var = tk.StringVar(value="arm")
        for lbl, val in [("机械臂相机", "arm"), ("侧边广角扫码", "qr"), ("双画面并排", "dual")]:
            ttk.Radiobutton(
                bar, text=lbl, variable=self.wifi_src_var, value=val,
                command=lambda v=val: self._send_wifi_cmd({"cmd": "source", "value": v}),
            ).pack(side=tk.LEFT, padx=2)

        ttk.Label(bar, text="画质:").pack(side=tk.LEFT, padx=(8, 2))
        self.wifi_q_var = tk.StringVar(value="72")
        q_cb = ttk.Combobox(bar, textvariable=self.wifi_q_var, values=["50", "65", "72", "85"], width=4)
        q_cb.pack(side=tk.LEFT, padx=2)
        q_cb.bind("<<ComboboxSelected>>", lambda _e: self._send_wifi_cmd({"cmd": "quality", "value": int(self.wifi_q_var.get())}))

        ttk.Button(bar, text="保存截图", command=self._save_wifi_snapshot).pack(side=tk.RIGHT, padx=3)
        self.wifi_stat_lbl = ttk.Label(bar, text="未连接 (仅调试用，校赛正式运行请关闭Wi-Fi)", foreground="#7f8c8d")
        self.wifi_stat_lbl.pack(side=tk.RIGHT, padx=8)

        body = ttk.Frame(tab)
        body.pack(fill=tk.BOTH, expand=True)

        # Left: Live Image Display
        vid_box = ttk.LabelFrame(body, text="Jetson 实时识别画面 (含叠加框/靶心/倾角线)", padding=4)
        vid_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))
        self.wifi_video_lbl = tk.Label(
            vid_box, text="等待连接 Jetson Wi-Fi 图传 (run_cumt_bridge.sh)...",
            bg="#111827", fg="#9ca3af", font=("Microsoft YaHei UI", 11),
            width=72, height=24,
        )
        self.wifi_video_lbl.pack(fill=tk.BOTH, expand=True)

        # Right: Recognition & Calculation Panel + Remote Mode Switch
        info_col = ttk.Frame(body, width=360)
        info_col.pack(side=tk.LEFT, fill=tk.Y)
        info_col.pack_propagate(False)

        mode_box = ttk.LabelFrame(info_col, text="远程切换 Jetson 识别模式", padding=6)
        mode_box.pack(fill=tk.X, pady=(0, 6))
        r1 = ttk.Frame(mode_box)
        r1.pack(fill=tk.X, pady=2)
        for lbl, u, c in [("空闲", 0, None), ("转盘", 1, None), ("三色环", 3, None), ("码垛", 8, None), ("广角扫码", 9, None)]:
            ttk.Button(
                r1, text=lbl, width=7,
                command=lambda unit=u, col=c: self._send_wifi_cmd({"cmd": "mode", "unit": unit, "color": col}),
            ).pack(side=tk.LEFT, padx=2)
        r2 = ttk.Frame(mode_box)
        r2.pack(fill=tk.X, pady=2)
        for lbl, col in [("单色红(1)", "red"), ("单色蓝(2)", "blue"), ("单色绿(3)", "green")]:
            ttk.Button(
                r2, text=lbl, width=9,
                command=lambda c=col: self._send_wifi_cmd({"cmd": "mode", "unit": 2, "color": c}),
            ).pack(side=tk.LEFT, padx=2)
        ttk.Button(
            r2, text="重置扫码锁", width=10,
            command=lambda: self._send_wifi_cmd({"cmd": "reset_qr"}),
        ).pack(side=tk.LEFT, padx=2)
        r3_m = ttk.Frame(mode_box)
        r3_m.pack(fill=tk.X, pady=(2, 0))
        ttk.Button(
            r3_m, text="🎯 白托盘RANSAC标定预览 (0x0A)",
            command=self._wifi_start_tray_cal_preview,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        res_box = ttk.LabelFrame(info_col, text="实时识别与计算结果", padding=6)
        res_box.pack(fill=tk.BOTH, expand=True, pady=(0, 6))
        self.wifi_res_text = tk.Text(res_box, font=("Consolas", 9), state=tk.DISABLED, wrap=tk.WORD)
        self.wifi_res_text.pack(fill=tk.BOTH, expand=True)

        sync_row = ttk.Frame(info_col)
        sync_row.pack(fill=tk.X)
        ttk.Button(
            sync_row, text="将锁定的扫码任务码下发给 H7 (TASK SET)",
            command=self._sync_wifi_qr_to_h7,
        ).pack(fill=tk.X)

    # -------------------------------------------------------------------------
    # Serial Connection & IO
    # -------------------------------------------------------------------------
    def _refresh_ports(self):
        ports = list_serial_ports()
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _toggle_connect(self):
        if self.ser is not None:
            self._disconnect()
            return
        port = self.port_var.get().strip()
        baud = int(self.baud_var.get().strip())
        try:
            self.ser = open_serial(port, baud)
        except Exception as exc:
            messagebox.showerror("串口连接失败", str(exc))
            return

        self.stop_event.clear()
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()
        self.conn_btn.config(text="断开")
        self._log(f"--- 已连接 {port} @ {baud} ---\n", "ok")
        self.send_cmd("PING")
        if self.telem_var.get():
            self.send_cmd("TELEM ON 100")
        self.after(200, lambda: self.send_cmd("PARAM LIST"))

    def _disconnect(self):
        self.stop_event.set()
        if self.ser is not None:
            try:
                self.ser.write(b"TELEM OFF\n")
                time.sleep(0.03)
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.conn_btn.config(text="连接")
        self.badge_state.config(text="未连接", bg="#7f8c8d")
        self._log("--- 已断开串口 ---\n")

    def _rx_loop(self):
        buf = bytearray()
        while not self.stop_event.is_set() and self.ser is not None:
            try:
                chunk = self.ser.read(256)
                if not chunk:
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    idx = buf.index(b"\n")
                    raw = bytes(buf[:idx]).decode("utf-8", errors="replace").strip()
                    del buf[: idx + 1]
                    if raw:
                        self.rx_queue.put(raw)
            except Exception as exc:
                self.rx_queue.put(f"__ERR__ {exc}")
                break

    def send_cmd(self, text: str):
        if self.ser is None:
            self._log(f"[未连接] {text}\n", "err")
            return
        try:
            self.ser.write((text.strip() + "\n").encode("ascii"))
            self._log(f">> {text.strip()}\n", "tx")
        except Exception as exc:
            self._log(f"[发送失败] {exc}\n", "err")

    def emergency_stop(self):
        if self.flow_running:
            self._stop_comp_flow("紧急急停 (!)", is_err=True)
        if self.cr_test_running:
            self._stop_crane_test("紧急急停 (!)", is_err=True, send_stop=False)
        if self.fc_running:
            self._stop_full_sim2real("紧急急停 (!)", is_err=True, send_stop=False)
        if self.ser is not None:
            try:
                self.ser.write(b"!")
                self._log(">> ! (紧急急停)\n", "err")
            except Exception as exc:
                self._log(f"[急停发送失败，请立即断电!] {exc}\n", "err")

    def _toggle_telem(self):
        if self.ser is not None:
            self.send_cmd("TELEM ON 100" if self.telem_var.get() else "TELEM OFF")

    # -------------------------------------------------------------------------
    # Incoming Line Handling & Live Plotting
    # -------------------------------------------------------------------------
    def _poll_rx_queue(self):
        try:
            for _ in range(40):
                line = self.rx_queue.get_nowait()
                if line.startswith("__ERR__ "):
                    self._log(f"[串口异常] {line[8:]}\n", "err")
                    self._disconnect()
                    break
                elif line.startswith("TEL "):
                    self._handle_telem(line[4:])
                elif line.startswith("P ") and "=" in line:
                    k, v = line[2:].split("=", 1)
                    k, v = k.strip(), v.strip()
                    self.params[k] = v
                    if k == "vis_cam_off_r" and hasattr(self, "cam_off_r_var"):
                        self.cam_off_r_var.set(v)
                        self._update_cam_offset_hint()
                    elif k == "vis_cam_off_f" and hasattr(self, "cam_off_f_var"):
                        self.cam_off_f_var.set(v)
                        self._update_cam_offset_hint()
                    elif k == "crane_yaw_off" and hasattr(self, "fc_yaw_off_var"):
                        try:
                            self.fc_yaw_off_var.set(f"{float(v):.3f}")
                        except ValueError:
                            pass
                    self._refresh_param_tree()
                else:
                    tag = "err" if line.startswith("ERR") else ("ok" if line.startswith("OK") else None)
                    self._log(f"<< {line}\n", tag)
                    if self.flow_running and line.startswith("ERR"):
                        self.flow_last_err = line
                    if self.cr_test_running and line.startswith("ERR"):
                        self.cr_test_last_err = line
                    if self.fc_running and line.startswith(("OK", "ERR")):
                        self.fc_ack_line = line
                        if line.startswith("ERR") and line != "ERR LINE":
                            self.fc_last_err = line
                        self.fc_ack_evt.set()
        except queue.Empty:
            pass
        self.after(40, self._poll_rx_queue)

    def _handle_telem(self, payload: str):
        kv = {}
        for tok in payload.split():
            if "=" in tok:
                k, v = tok.split("=", 1)
                kv[k] = v
        self.telem = kv
        self.telem_rx_t = time.monotonic()

        st = kv.get("st", "--")
        self.last_state = st
        st_colors = {"ARMED": "#27ae60", "BUSY": "#e67e22", "FAULT": "#c0392b", "DISARMED": "#2c3e50"}
        self.badge_state.config(text=f"状态:{st}", bg=st_colors.get(st, "#34495e"))

        imu_ok = kv.get("imu", "0") == "1"
        yaw = float(kv.get("yaw", "0"))
        gz = float(kv.get("gz", "0"))
        self.badge_imu.config(
            text=f"IMU:{'OK' if imu_ok else 'OFF'} {yaw:+.1f}°",
            bg="#27ae60" if imu_ok else "#c0392b",
        )
        self.imu_readout.config(
            text=f"Yaw: {yaw:+7.2f}°   |   Gz: {gz:+7.2f} °/s   |   健康: {'在线' if imu_ok else '离线/未接'}"
        )
        self.yaw_hist.append(yaw)
        self.gz_hist.append(gz)
        if len(self.yaw_hist) > 180:
            self.yaw_hist.pop(0)
            self.gz_hist.pop(0)
        self._draw_imu_plot()

        # Crane readout
        cr_st = int(kv.get("cr", "0"))
        cy, cr_r, cz, cl = kv.get("cy", "0"), kv.get("cr_r", "0"), kv.get("cz", "0"), kv.get("cl", "0")
        ce = int(kv.get("ce", "0"))
        self.badge_crane.config(
            text=f"塔吊:{CRANE_STATE_NAMES.get(cr_st, '?')}",
            bg="#c0392b" if cr_st == 3 else ("#e67e22" if cr_st in (1, 2) else "#2980b9"),
        )
        self.crane_readout.config(
            text=f"塔吊状态: {CRANE_STATE_NAMES.get(cr_st, '?')}  |  5号Yaw: {cy}°  6号R: {cr_r} mm  7号Z: {cz} mm  爪子: {cl} us"
        )
        lo_y, hi_y = self._get_crane_limit("yaw")
        lo_r, hi_r = self._get_crane_limit("r")
        lo_z, hi_z = self._get_crane_limit("z")
        lo_c, hi_c = self._get_crane_limit("claw")
        for lbl, key_val, unit, title, lo, hi, margin_warn, ok in [
            (self.crane_pos_yaw_lbl, cy,   "°",  "5号 Yaw",   lo_y, hi_y, 10.0, bool(ce & 1)),
            (self.crane_pos_r_lbl,   cr_r, "mm", "6号 伸缩R", lo_r, hi_r,  5.0, bool(ce & 2)),
            (self.crane_pos_z_lbl,   cz,   "mm", "7号 升降Z", lo_z, hi_z,  5.0, bool(ce & 4)),
        ]:
            col = "#7f8c8d"
            tag = "未回读"
            if ok:
                try:
                    fv = float(key_val)
                    if fv < lo - 0.5 or fv > hi + 0.5:
                        col = "#c0392b"
                        tag = "超限!"
                    elif fv <= lo + margin_warn or fv >= hi - margin_warn:
                        col = "#e67e22"
                        tag = "近限位"
                    else:
                        col = "#27ae60"
                        tag = "在线"
                except ValueError:
                    col = "#27ae60"
                    tag = "在线"
            lbl.config(
                text=f"{title}: {key_val} {unit}\n[{self._fmt_num(lo)}~{self._fmt_num(hi)}{unit}] {tag}",
                foreground=col,
            )
        self.crane_pos_claw_lbl.config(text=f"U23 夹爪: {cl} us [{int(lo_c)}~{int(hi_c)}]")
        self._update_crane_test_telem(cy, cr_r, cz, cl, ce, cr_st)

        # Vision readout & target canvas
        vis_ok = kv.get("vis", "0") == "1"
        vx = int(kv.get("vx", "0"))
        vy = int(kv.get("vy", "0"))
        vdy = int(kv.get("vdy", "0"))
        vc = int(kv.get("vc", "0"))
        vm = int(kv.get("vm", "0"))
        al = kv.get("al", "0:0:0").split(":")
        al_st = int(al[2]) if len(al) == 3 else 0
        self.badge_vis.config(
            text=f"视觉:{'OK' if vis_ok else '无'} ({ALIGN_STATUS_NAMES.get(al_st, '')})",
            bg="#27ae60" if vis_ok else "#7f8c8d",
        )
        self.vis_info_lbl.config(
            text=f"视觉:{'新鲜' if vis_ok else '超时'} 模式:0x{vm:02X} 颜色:{CUMT_COLOR_NAMES.get(vc, vc)} 坐标:({vx},{vy}) dy:{vdy} 对准:{kv.get('al','--')}"
        )
        self._draw_vis_canvas(vis_ok, vx, vy, vdy, vc)

    def _draw_imu_plot(self):
        c = self.imu_canvas
        w = max(c.winfo_width(), 300)
        h = max(c.winfo_height(), 200)
        c.delete("all")
        mid = h / 2.0
        c.create_line(0, mid, w, mid, fill="#45475a", dash=(4, 4))
        c.create_text(8, 12, text="+180°", fill="#7f849c", anchor=tk.W, font=("Consolas", 8))
        c.create_text(8, h - 12, text="-180°", fill="#7f849c", anchor=tk.W, font=("Consolas", 8))

        if len(self.yaw_hist) < 2:
            return
        step_x = w / 180.0
        pts_y = []
        pts_g = []
        for i, (y, g) in enumerate(zip(self.yaw_hist, self.gz_hist)):
            x = i * step_x
            py = mid - (y / 180.0) * (h * 0.45)
            pg = mid - (max(-180.0, min(180.0, g)) / 180.0) * (h * 0.45)
            pts_y.extend([x, py])
            pts_g.extend([x, pg])
        c.create_line(*pts_y, fill="#89b4fa", width=2)
        c.create_line(*pts_g, fill="#fab387", width=1)

    def _draw_vis_canvas(self, fresh: bool, vx: int, vy: int, vdy: int, vc: int):
        c = self.vis_canvas
        c.delete("all")
        sx, sy = 480.0 / 320.0, 360.0 / 240.0
        tu = float(self.params.get("vis_ring_f_u", "160"))
        tv = float(self.params.get("vis_ring_f_v", "120"))
        # Target crosshair
        cx, cy = tu * sx, tv * sy
        c.create_line(cx, 0, cx, 360, fill="#2ecc71", dash=(3, 3))
        c.create_line(0, cy, 480, cy, fill="#2ecc71", dash=(3, 3))
        c.create_oval(cx - 12, cy - 12, cx + 12, cy + 12, outline="#2ecc71")

        if fresh:
            px, py = vx * sx, vy * sy
            col = CUMT_COLOR_HEX.get(vc, "#f1c40f")
            c.create_oval(px - 8, py - 8, px + 8, py + 8, fill=col, outline="white", width=2)
            # Tilt indicator line
            c.create_line(px - 45, py - vdy * 0.5, px + 45, py + vdy * 0.5, fill="#f39c12", width=2)
            c.create_text(px + 12, py - 12, text=f"({vx},{vy}) dy={vdy}", fill="white", anchor=tk.W, font=("Consolas", 9))

    # -------------------------------------------------------------------------
    # User Action Handlers
    # -------------------------------------------------------------------------
    def _send_move(self, key: str):
        verb = "MOVEC" if self.move_cl_var.get() else "MOVE"
        self.send_cmd(f"{verb} {key} {self.spd_var.get().strip()} {self.dist_var.get().strip()}")

    @staticmethod
    def _fmt_num(val: float) -> str:
        rounded = round(val, 2)
        if abs(rounded - round(rounded)) < 1e-6:
            return str(int(round(rounded)))
        return f"{rounded:g}"

    def _sync_crane_from_telem(self):
        if not self.telem:
            self._log("[提示] 尚未收到遥测数据，请先开启「实时遥测」并连接串口\n", "err")
            return
        if "cy" in self.telem:
            self.cy_var.set(self._fmt_num(float(self.telem["cy"])))
        if "cr_r" in self.telem:
            self.cr_var.set(self._fmt_num(float(self.telem["cr_r"])))
        if "cz" in self.telem:
            self.cz_var.set(self._fmt_num(float(self.telem["cz"])))
        if "cl" in self.telem:
            us = max(500, min(2500, int(float(self.telem["cl"]))))
            self.claw_var.set(us)
            self.claw_lbl.config(text=f"{us} us")

    def _reset_crane_limits(self):
        self.lim_yaw_min.set("-280")
        self.lim_yaw_max.set("115")
        self.lim_r_min.set("0")
        self.lim_r_max.set("142")
        self.lim_z_min.set("-64")
        self.lim_z_max.set("95")
        self.lim_claw_min.set("1479")
        self.lim_claw_max.set("2100")
        self._log("[提示] 已恢复 R11 实车标定软限位 (Yaw -280~+115°, R 0~142mm, Z -64~+95mm[R<68限≤+38], 爪 1479~2100us)\n", "ok")

    def _get_crane_limit(self, axis: str):
        defaults = {
            "yaw":  (self.lim_yaw_min,  self.lim_yaw_max,  -280.0,  115.0),
            "r":    (self.lim_r_min,    self.lim_r_max,       0.0,  142.0),
            "z":    (self.lim_z_min,    self.lim_z_max,     -64.0,   95.0),
            "claw": (self.lim_claw_min, self.lim_claw_max, 1479.0, 2100.0),
        }
        vmin, vmax, d_lo, d_hi = defaults[axis]
        try:
            lo = float(vmin.get().strip())
        except ValueError:
            lo = d_lo
        try:
            hi = float(vmax.get().strip())
        except ValueError:
            hi = d_hi
        if lo > hi:
            lo, hi = hi, lo
        return lo, hi

    def _jog_crane_axis(self, axis: str, sign: int):
        if axis == "claw":
            try:
                step = abs(float(self.step_claw_var.get().strip()))
            except ValueError:
                step = 50.0
                self.step_claw_var.set("50")
            lo_c, hi_c = self._get_crane_limit("claw") if self.jog_limit_en_var.get() else (500.0, 2500.0)
            lo_c = max(500.0, lo_c)
            hi_c = min(2500.0, hi_c)
            cur_us = float(self.claw_var.get())
            target_us = cur_us + sign * step
            if self.jog_limit_en_var.get():
                if sign > 0 and cur_us >= hi_c:
                    self._log(f"[软限位拦截] 夹爪当前 {int(cur_us)} us 已达上限 {int(hi_c)} us\n", "err")
                    return
                if sign < 0 and cur_us <= lo_c:
                    self._log(f"[软限位拦截] 夹爪当前 {int(cur_us)} us 已达下限 {int(lo_c)} us\n", "err")
                    return
                target_us = max(lo_c, min(hi_c, target_us))
            new_us = int(round(max(500.0, min(2500.0, target_us))))
            self.claw_var.set(new_us)
            self.claw_lbl.config(text=f"{new_us} us")
            self.send_cmd(f"CRANE CLAW {new_us}")
            return

        axis_meta = {
            "yaw": (self.step_yaw_var, "30",  "Y", 360.0, "cy",   1, "5号 Yaw",   "°"),
            "r":   (self.step_r_var,   "4",   "R", 200.0, "cr_r", 2, "6号 伸缩R", "mm"),
            "z":   (self.step_z_var,   "4.7", "Z", 200.0, "cz",   4, "7号 升降Z", "mm"),
        }
        s_var, s_def, code, max_step, t_key, enc_bit, ax_name, unit = axis_meta[axis]
        try:
            step = abs(float(s_var.get().strip()))
        except ValueError:
            step = float(s_def)
            s_var.set(s_def)
        step = min(step, max_step)
        delta = sign * step

        # Soft travel limit & anti-tray-collision interlock using live 0x36 encoder feedback
        if self.jog_limit_en_var.get():
            ce = int(self.telem.get("ce", "0")) if self.telem else 0
            # Anti-tray-collision guard: when Z=0 is resting on the tray rims, block Yaw rotation until Z <= -15 mm!
            if axis == "yaw" and (ce & 4) and ("cz" in self.telem):
                try:
                    cur_z = float(self.telem["cz"])
                    if cur_z > -15.0:
                        self._log(
                            f"[防撞托盘拦截] 7号 Z 当前={cur_z:.1f}mm (未抬离托盘杯沿)，"
                            f"请先点「Z - 上升↑」抬至 -15mm 以上再旋转 Yaw！（如需强转请先取消勾选软限位）\n",
                            "err",
                        )
                        return
                except ValueError:
                    pass
            if (ce & enc_bit) and (t_key in self.telem):
                try:
                    cur = float(self.telem[t_key])
                    lo, hi = self._get_crane_limit(axis)
                    # R-zoned anti-chassis-collision guard on Z downward jog:
                    # When claw base is inside chassis footprint (R < 68mm, or non-work Yaw with R < 110mm), cap Z <= +38mm!
                    chassis_capped = False
                    if axis == "z" and delta > 0 and (ce & 2) and ("cr_r" in self.telem):
                        try:
                            cur_r = float(self.telem["cr_r"])
                            cur_y = float(self.telem["cy"]) if ((ce & 1) and ("cy" in self.telem)) else 0.0
                            over_chassis = (cur_r < 68.0) or ((cur_y > -105.0 or cur_y < -215.0) and cur_r < 110.0)
                            if over_chassis and hi > 38.0:
                                hi = 38.0
                                chassis_capped = True
                        except ValueError:
                            pass
                    # Always allow backing back toward [lo, hi]; only block/clamp moving past the boundary
                    if delta > 0:
                        if cur >= hi - 1e-3:
                            reason = "防压底盘上板限位(+38mm，请先转至工作侧并将R伸至≥68mm)" if chassis_capped else f"上限 {hi:g}{unit}"
                            self._log(
                                f"[软限位拦截] {ax_name} 当前={cur:.1f}{unit} 已达{reason}，"
                                f"禁止继续正向点动（可反向回退或取消勾选软限位）\n",
                                "err",
                            )
                            return
                        if cur + delta > hi:
                            delta = hi - cur
                            tag_note = "防压底盘上限(+38mm)" if chassis_capped else f"上限 {hi:g}{unit}"
                            self._log(
                                f"[软限位裁剪] {ax_name} 距{tag_note} 仅余 {delta:.2f}{unit}，自动裁剪本次步长\n",
                                "tx",
                            )
                    elif delta < 0:
                        if cur <= lo + 1e-3:
                            self._log(
                                f"[软限位拦截] {ax_name} 当前={cur:.1f}{unit} 已达下限 {lo:g}{unit}，"
                                f"禁止继续负向点动（可反向回退或取消勾选软限位）\n",
                                "err",
                            )
                            return
                        if cur + delta < lo:
                            delta = lo - cur
                            self._log(
                                f"[软限位裁剪] {ax_name} 距下限 {lo:g}{unit} 仅余 {abs(delta):.2f}{unit}，自动裁剪本次步长\n",
                                "tx",
                            )
                except ValueError:
                    pass
            else:
                self._log(f"[提示] {ax_name} 尚未收到 0x36 实时位置，软限位暂未介入（请确认连接并开启遥测）\n", "tx")

        delta_str = self._fmt_num(delta)
        self.send_cmd(f"CRANE REL {code} {delta_str}")

    def _on_vis_canvas_click(self, event):
        x = max(0, min(319, int(event.x * 320.0 / 480.0)))
        y = max(0, min(239, int(event.y * 240.0 / 360.0)))
        self.send_cmd(f"VIS SIM {self.sim_mode.get()} {x} {y} {self.sim_dy.get()} {self.sim_col.get()}")

    def _start_vis_align(self, kind: str):
        col = self.vis_col_var.get().strip() or "0"
        anc = self.vis_anchor_var.get().strip()
        cmd = f"VIS ALIGN {kind} {col}" + (f" {anc}" if anc else "")
        self.send_cmd(cmd)

    def _get_cam_offset_mm(self):
        try:
            off_r = max(-25.0, min(25.0, float(self.cam_off_r_var.get().strip())))
        except ValueError:
            off_r = 6.5
            self.cam_off_r_var.set("6.5")
        try:
            off_f = max(-25.0, min(25.0, float(self.cam_off_f_var.get().strip())))
        except ValueError:
            off_f = 5.0
            self.cam_off_f_var.set("5.0")
        return off_r, off_f

    def _cam_offset_target_px(self, depth_mm: float):
        """Convert physical camera offset (right, fwd in mm) into shifted claw pixel center (u, v) on 320x240."""
        off_r, off_f = self._get_cam_offset_mm()
        # MaixCAM Pro fovy=58 deg at 320x240 -> fy = fx = 120 / tan(29 deg) = 216.486 px
        f_px = 120.0 / math.tan(math.radians(29.0))
        # Camera shifted +right means claw appears LEFT (-u) in image; +fwd (+Y_cam=up) means claw appears DOWN (+v)
        u_t = 160.0 - (off_r / max(40.0, depth_mm)) * f_px
        v_t = 120.0 + (off_f / max(40.0, depth_mm)) * f_px
        return round(u_t, 1), round(v_t, 1)

    def _update_cam_offset_hint(self):
        off_r, off_f = self._get_cam_offset_mm()
        # At Z_SAFE=-53mm -> camera Z ≈ 286.4mm: ground ring depth≈286mm, ground piece top≈216mm, turntable top≈126mm
        ur, vr = self._cam_offset_target_px(286.0)
        ug, vg = self._cam_offset_target_px(216.0)
        ut, vt = self._cam_offset_target_px(126.0)
        self.cam_off_hint.config(
            text=(
                f"当前偏置: 右偏={off_r:+.1f}mm, 前偏={off_f:+.1f}mm (相机偏右→图像中夹爪中心偏左)\n"
                f"320×240 夹爪靶心参考: 地面环({ur},{vr}) | 地面物块({ug},{vg}) | 转盘物块({ut},{vt})"
            )
        )

    def _send_cam_offset(self):
        off_r, off_f = self._get_cam_offset_mm()
        self._update_cam_offset_hint()
        self.send_cmd(f"PARAM SET vis_cam_off_r {off_r:.2f}")
        self.send_cmd(f"PARAM SET vis_cam_off_f {off_f:.2f}")
        self._log(f"[视觉偏置] 已下发相机打印件偏置: 右偏={off_r:+.2f}mm, 前偏={off_f:+.2f}mm\n", "ok")

    def _apply_cam_offset_to_px(self):
        self._send_cam_offset()
        ur, vr = self._cam_offset_target_px(286.0)
        ug, vg = self._cam_offset_target_px(216.0)
        ut, vt = self._cam_offset_target_px(126.0)
        for pname, val in [
            ("vis_ring_c_u", ur), ("vis_ring_c_v", vr),
            ("vis_ring_f_u", ur), ("vis_ring_f_v", vr),
            ("vis_mat_u", ug),    ("vis_mat_v", vg),
            ("vis_stack_u", ug),  ("vis_stack_v", vg),
            ("vis_turn_u", ut),   ("vis_turn_v", vt),
        ]:
            self.params[pname] = f"{val:.1f}"
            self.send_cmd(f"PARAM SET {pname} {val:.1f}")
        self._refresh_param_tree()
        self._log(f"[视觉靶心] 已按相机偏置同步像素靶心: 环({ur},{vr}) / 物料({ug},{vg}) / 转盘({ut},{vt})\n", "ok")

    def _reset_cam_offset(self):
        self.cam_off_r_var.set("3.5")
        self.cam_off_f_var.set("5.0")
        self._update_cam_offset_hint()
        self._log("[视觉偏置] 已恢复实测默认相机偏置: 右偏 +3.5 mm, 前偏 +5.0 mm\n", "ok")

    def _send_task_code(self):
        code = self.task_var.get().strip()
        self.send_cmd(f"TASK SET {code}")
        self._update_task_preview()

    def _update_task_preview(self):
        code = self.task_var.get().strip()
        if not re.fullmatch(r"[123]{3}\+[123]{3}\+[123]{3}\+[123]{3}", code):
            self.task_desc.config(text="格式提示: 4组3位数字，例如 132+231+213+132")
            return
        g1, g2, g3, g4 = code.split("+")
        cmap = {"1": "红", "2": "蓝", "3": "绿"}
        ring_by_color = {g1[i]: g2[i] for i in range(3)}
        b1 = " → ".join(f"{cmap[g1[i]]}(环{g2[i]})" for i in range(3))
        b2 = " → ".join(f"{cmap[g3[i]]}(粗环{g4[i]}/码垛环{ring_by_color.get(g3[i], '?')})" for i in range(3))
        self.task_desc.config(text=f"第1批(粗+暂同环): {b1}\n第2批(暂存同色码垛): {b2}")

    def _refresh_param_tree(self):
        selected = self.p_name_var.get()
        self.param_tree.delete(*self.param_tree.get_children())
        for k, v in self.params.items():
            iid = self.param_tree.insert("", tk.END, values=(k, v))
            if k == selected:
                self.param_tree.selection_set(iid)

    def _on_param_select(self, _event):
        sel = self.param_tree.selection()
        if sel:
            name, val = self.param_tree.item(sel[0], "values")
            self.p_name_var.set(name)
            self.p_val_var.set(val)

    def _apply_param(self):
        name = self.p_name_var.get().strip()
        val = self.p_val_var.get().strip()
        if name and val:
            self.send_cmd(f"PARAM SET {name} {val}")
            self.params[name] = val
            self._refresh_param_tree()

    def _reset_params(self):
        self.send_cmd("PARAM RESET")
        self.after(200, lambda: self.send_cmd("PARAM LIST"))

    def _export_params(self):
        if not self.params:
            messagebox.showinfo("提示", "请先点击“读取全部参数”获取当前固件参数。")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".txt",
            initialfile="tuned_params_backup.txt",
            filetypes=[("Text/Header", "*.txt;*.h"), ("All", "*.*")],
        )
        if not path:
            return
        lines = [f"// Exported from H7 Debug GUI at {time.strftime('%Y-%m-%d %H:%M:%S')}"]
        for k, v in self.params.items():
            lines.append(f"// {k} = {v}")
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        messagebox.showinfo("导出成功", f"已保存 {len(self.params)} 项参数到:\n{path}")

    def _send_raw_entry(self):
        cmd = self.raw_cmd_var.get().strip()
        if cmd:
            self.send_cmd(cmd)
            self.raw_cmd_var.set("")

    def _log(self, msg: str, tag=None):
        self.log_text.config(state=tk.NORMAL)
        if tag:
            self.log_text.insert(tk.END, msg, tag)
        else:
            self.log_text.insert(tk.END, msg)
        self.log_text.see(tk.END)
        self.log_text.config(state=tk.DISABLED)

    def _clear_log(self):
        self.log_text.config(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.config(state=tk.DISABLED)

    # -------------------------------------------------------------------------
    # Jetson Wi-Fi Video & Result Stream Client (Tab 5)
    # -------------------------------------------------------------------------
    def _toggle_wifi(self):
        if not self.wifi_stop.is_set() and (self.wifi_sock is not None or (self.wifi_thread is not None and self.wifi_thread.is_alive())):
            self._disconnect_wifi()
            return
        if Image is None or ImageTk is None:
            messagebox.showerror("缺少 Pillow", "当前 Python 环境未安装 Pillow，无法解码 JPEG 图传。")
            return
        host = self.wifi_host_var.get().strip()
        try:
            port = int(self.wifi_port_var.get().strip())
        except ValueError as exc:
            messagebox.showerror("Jetson 图传端口无效", f"{exc}")
            return

        self.wifi_stop.clear()
        self._wifi_last_src = self.wifi_src_var.get()
        try:
            self._wifi_last_q = int(self.wifi_q_var.get())
        except ValueError:
            self._wifi_last_q = 72
        self.wifi_conn_btn.config(text="断开图传")
        self.wifi_stat_lbl.config(text=f"正在连接 {host}:{port} ...", foreground="#e67e22")
        self._log(f"--- 启动 Jetson Wi-Fi 图传连接 {host}:{port} (支持自动重连) ---\n", "ok")
        self.wifi_thread = threading.Thread(target=self._wifi_rx_loop, args=(host, port), daemon=True)
        self.wifi_thread.start()

    def _disconnect_wifi(self):
        self.wifi_stop.set()
        sock = self.wifi_sock
        self.wifi_sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self.wifi_conn_btn.config(text="连接图传")
        self.wifi_stat_lbl.config(text="未连接", foreground="#7f8c8d")

    def _send_wifi_cmd(self, payload: dict):
        if payload.get("cmd") == "source" and "value" in payload:
            self._wifi_last_src = payload["value"]
        elif payload.get("cmd") == "quality" and "value" in payload:
            self._wifi_last_q = int(payload["value"])
        sock = self.wifi_sock
        if sock is None:
            return
        try:
            raw = json.dumps(payload, ensure_ascii=True).encode("utf-8")
            sock.sendall(struct.pack("!I", len(raw)) + raw)
        except OSError as exc:
            self._log(f"[Wi-Fi 指令发送失败] {exc}\n", "err")

    def _recv_exact(self, sock, size: int, max_idle_s: float = 8.0) -> bytes:
        buf = bytearray()
        last_rx = time.monotonic()
        while len(buf) < size:
            if self.wifi_stop.is_set():
                raise EOFError("已手动断开")
            try:
                chunk = sock.recv(size - len(buf))
            except socket.timeout:
                if (time.monotonic() - last_rx) >= max_idle_s:
                    raise TimeoutError("超过 %.0fs 未收到画面" % max_idle_s)
                continue
            if not chunk:
                raise EOFError("Jetson 图传连接已断开")
            buf.extend(chunk)
            last_rx = time.monotonic()
        return bytes(buf)

    def _wifi_push_event(self, item):
        if self.wifi_queue.full():
            try:
                self.wifi_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self.wifi_queue.put_nowait(item)
        except queue.Full:
            pass

    def _wifi_rx_loop(self, host: str, port: int):
        while not self.wifi_stop.is_set():
            sock = None
            try:
                sock = socket.create_connection((host, port), timeout=4.0)
                sock.settimeout(1.5)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                self.wifi_sock = sock
                self._wifi_push_event(("status", f"已连接 {host}:{port}", "#27ae60"))
                self._send_wifi_cmd({"cmd": "source", "value": getattr(self, "_wifi_last_src", "arm")})
                self._send_wifi_cmd({"cmd": "quality", "value": getattr(self, "_wifi_last_q", 72)})

                while not self.wifi_stop.is_set():
                    jlen, = struct.unpack("!I", self._recv_exact(sock, 4))
                    if not 0 < jlen <= 512 * 1024:
                        raise ValueError("Invalid JSON length")
                    meta = json.loads(self._recv_exact(sock, jlen).decode("utf-8"))
                    blen, = struct.unpack("!I", self._recv_exact(sock, 4))
                    if not 0 < blen <= 4 * 1024 * 1024:
                        raise ValueError("Invalid JPEG length")
                    jpeg = self._recv_exact(sock, blen)
                    self.wifi_last_meta = meta
                    self.wifi_last_meta_t = time.monotonic()
                    self._wifi_push_event(("frame", meta, jpeg))
            except Exception as exc:
                if not self.wifi_stop.is_set():
                    self._wifi_push_event(("reconnecting", str(exc), None))
            finally:
                if self.wifi_sock is sock:
                    self.wifi_sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
            if not self.wifi_stop.is_set():
                self.wifi_stop.wait(1.5)

    def _poll_wifi_queue(self):
        latest = None
        try:
            while True:
                item = self.wifi_queue.get_nowait()
                if item[0] == "status":
                    self.wifi_stat_lbl.config(text=item[1], foreground=item[2])
                    self._log(f"--- Jetson 图传: {item[1]} ---\n", "ok")
                elif item[0] == "reconnecting":
                    self.wifi_stat_lbl.config(text=f"图传波动，自动重连中 ({item[1]})...", foreground="#e67e22")
                    self._log(f"[Jetson 图传重连中] {item[1]}\n", "err")
                    latest = None
                else:
                    latest = item
        except queue.Empty:
            pass

        if latest is not None:
            _, meta, jpeg = latest
            self._render_wifi_frame(meta, jpeg)
        self.after(20, self._poll_wifi_queue)

    def _render_wifi_frame(self, meta: dict, jpeg: bytes):
        self.wifi_last_jpeg = jpeg
        self.wifi_last_meta = meta
        self.wifi_last_meta_t = time.monotonic()
        try:
            img = Image.open(io.BytesIO(jpeg))
            max_w = max(self.wifi_video_lbl.winfo_width() - 8, 480)
            max_h = max(self.wifi_video_lbl.winfo_height() - 8, 360)
            scale = min(max_w / float(img.width), max_h / float(img.height))
            new_size = (max(1, int(img.width * scale)), max(1, int(img.height * scale)))
            if new_size != img.size:
                img = img.resize(new_size, Image.BILINEAR)
            self.wifi_photo = ImageTk.PhotoImage(img)
            self.wifi_video_lbl.config(image=self.wifi_photo, text="")
        except Exception:
            pass

        fps = meta.get("fps", 0)
        alg_ms = meta.get("alg_ms", 0)
        src = meta.get("source", "--")
        w, h = meta.get("width", 0), meta.get("height", 0)
        self.wifi_stat_lbl.config(
            text=f"图传在线 | {src.upper()} {w}x{h} | {fps} FPS | 算法 {alg_ms} ms",
            foreground="#27ae60",
        )

        det = meta.get("detections") or {}
        comp = meta.get("computed") or {}
        qr = meta.get("qr") or {}
        colors = det.get("colors") or {}
        circles = det.get("circles")
        locked = qr.get("locked_code") or comp.get("qr_locked") or ""
        if locked:
            self.wifi_last_qr_locked = locked

        unit = meta.get("unit", 0)
        lines = [
            f"模式 unit: 0x{int(unit):02X}   目标色: {meta.get('target_color', '--')}",
            f"靶心设定 : ({meta.get('target_u', 160)}, {meta.get('target_v', 120)})",
            "--- 识别坐标 (320x240) ---",
            f"  红(1): {colors.get('red')}",
            f"  蓝(2): {colors.get('blue')}",
            f"  绿(3): {colors.get('green')}",
            f"  三环 : {circles}",
            "--- 计算与闭环误差 ---",
            f"  中心点 : {comp.get('center')}",
            f"  误差px : ex={comp.get('ex_px')}  ey={comp.get('ey_px')}",
            f"  倾角dy : {comp.get('tilt_dy')}",
            f"  色序   : {comp.get('order_names', '--')}",
            f"  发H7帧 : {comp.get('uart_tx_hex') or '(本帧无目标)'}",
            "--- 侧边广角扫码 ---",
            f"  实时读 : {qr.get('raw') or '(扫描中)'}",
            f"  已锁定 : {locked or '(未锁定)'}",
            f"  通道   : pass={qr.get('pass_used', 0)}  qr_fps={meta.get('qr_fps', 0)}",
        ]
        self.wifi_res_text.config(state=tk.NORMAL)
        self.wifi_res_text.delete("1.0", tk.END)
        self.wifi_res_text.insert(tk.END, "\n".join(lines))
        self.wifi_res_text.config(state=tk.DISABLED)

    def _sync_wifi_qr_to_h7(self):
        if not self.wifi_last_qr_locked:
            messagebox.showinfo("提示", "侧边广角摄像头尚未锁定有效任务码。")
            return
        self.task_var.set(self.wifi_last_qr_locked)
        self._send_task_code()

    def _save_wifi_snapshot(self):
        if not self.wifi_last_jpeg:
            messagebox.showinfo("提示", "当前暂无可保存的图传画面。")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".jpg",
            initialfile=f"jetson_frame_{time.strftime('%H%M%S')}.jpg",
            filetypes=[("JPEG Image", "*.jpg")],
        )
        if path:
            with open(path, "wb") as f:
                f.write(self.wifi_last_jpeg)
            self._log(f"--- 已保存图传截图: {path} ---\n", "ok")

    # -------------------------------------------------------------------------
    # Tab 6: CUMT Competition Chassis Traversal Flow (One-Button & Details)
    # -------------------------------------------------------------------------
    def _build_tab_comp_flow(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="6. 校赛底盘路线一键跑")

        ctrl = ttk.LabelFrame(tab, text="工训赛底盘联调流程配置 (仅动底盘 1–4 + IMU，完全不动 5–7)", padding=8)
        ctrl.pack(fill=tk.X, pady=(0, 6))

        r1 = ttk.Frame(ctrl)
        r1.pack(fill=tk.X, pady=2)
        ttk.Label(r1, text="路线流程:").pack(side=tk.LEFT)
        self.flow_preset_var = tk.StringVar(value="batch1_loop")
        ttk.Combobox(
            r1,
            textvariable=self.flow_preset_var,
            values=["batch1_loop", "full_2batch", "cross_diag_turn"],
            state="readonly",
            width=18,
        ).pack(side=tk.LEFT, padx=4)
        self.flow_preset_lbl = ttk.Label(r1, text="", foreground="#2980b9")
        self.flow_preset_lbl.pack(side=tk.LEFT, padx=4)

        ttk.Label(r1, text="出发区:").pack(side=tk.LEFT, padx=(10, 2))
        self.flow_start_var = tk.StringVar(value="启停区1(左下)")
        ttk.Combobox(
            r1,
            textvariable=self.flow_start_var,
            values=["启停区1(左下)", "启停区2(左上)"],
            state="readonly",
            width=13,
        ).pack(side=tk.LEFT, padx=2)

        r2 = ttk.Frame(ctrl)
        r2.pack(fill=tk.X, pady=4)
        ttk.Label(r2, text="巡航速度(mm/s):").pack(side=tk.LEFT)
        self.flow_spd_var = tk.StringVar(value="200")
        ttk.Entry(r2, textvariable=self.flow_spd_var, width=6).pack(side=tk.LEFT, padx=3)

        ttk.Label(r2, text="场地缩尺:").pack(side=tk.LEFT, padx=(8, 2))
        self.flow_scale_var = tk.StringVar(value="1.0 (标准2.4m)")
        ttk.Combobox(
            r2,
            textvariable=self.flow_scale_var,
            values=["1.0 (标准2.4m)", "0.5 (半尺1.2m)", "0.3 (桌面0.7m)"],
            state="readonly",
            width=15,
        ).pack(side=tk.LEFT, padx=2)

        ttk.Label(r2, text="工位停留(s):").pack(side=tk.LEFT, padx=(8, 2))
        self.flow_dwell_var = tk.StringVar(value="0.8")
        ttk.Entry(r2, textvariable=self.flow_dwell_var, width=5).pack(side=tk.LEFT, padx=3)

        ttk.Button(r2, text="刷新预览", command=self._rebuild_flow_preview).pack(side=tk.LEFT, padx=6)
        self.flow_start_btn = tk.Button(
            r2, text="▶ 一键启动底盘流程", bg="#27ae60", fg="white",
            font=("Microsoft YaHei UI", 10, "bold"), padx=12, pady=3,
            command=self._start_comp_flow,
        )
        self.flow_start_btn.pack(side=tk.RIGHT, padx=4)
        self.flow_stop_btn = tk.Button(
            r2, text="⏹ 停止流程", bg="#e67e22", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=3,
            command=lambda: self._stop_comp_flow("已手动停止流程"),
            state=tk.DISABLED,
        )
        self.flow_stop_btn.pack(side=tk.RIGHT, padx=4)

        body = ttk.Frame(tab)
        body.pack(fill=tk.BOTH, expand=True)

        # Left: Task step details table
        left = ttk.LabelFrame(body, text="任务步骤详情 (实时状态 / 耗时 / 到位偏航)", padding=6)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        cols = ("idx", "name", "cmd", "status", "dt", "yaw")
        self.flow_tree = ttk.Treeview(left, columns=cols, show="headings", height=16)
        for c, title, w in [
            ("idx", "#", 32),
            ("name", "工位与动作说明", 210),
            ("cmd", "下发指令", 155),
            ("status", "状态", 78),
            ("dt", "耗时", 60),
            ("yaw", "到位Yaw", 72),
        ]:
            self.flow_tree.heading(c, text=title)
            self.flow_tree.column(c, width=w, anchor=tk.W if c in ("name", "cmd") else tk.CENTER)
        vsb = ttk.Scrollbar(left, orient=tk.VERTICAL, command=self.flow_tree.yview)
        self.flow_tree.configure(yscrollcommand=vsb.set)
        self.flow_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)

        # Right: 2.4x2.4m field map + live summary
        right = ttk.LabelFrame(body, text="2400×2400mm 校赛场地路径图与实时详情", padding=6)
        right.pack(side=tk.RIGHT, fill=tk.Y)

        self.flow_canvas = tk.Canvas(right, width=360, height=360, bg="#ecf0f1")
        self.flow_canvas.pack()

        self.flow_summary_lbl = ttk.Label(
            right,
            text="未启动 | 请将车头朝下(W/正对下方原料区)放在对应启停区中央",
            font=("Consolas", 9),
            justify=tk.LEFT,
            wraplength=355,
        )
        self.flow_summary_lbl.pack(fill=tk.X, pady=(6, 0))

        self.flow_preset_var.trace_add("write", lambda *_: self._rebuild_flow_preview())
        self.flow_start_var.trace_add("write", lambda *_: self._rebuild_flow_preview())
        self.flow_scale_var.trace_add("write", lambda *_: self._rebuild_flow_preview())
        self.flow_spd_var.trace_add("write", lambda *_: self._rebuild_flow_preview())
        self.flow_dwell_var.trace_add("write", lambda *_: self._rebuild_flow_preview())
        self._rebuild_flow_preview()

    def _build_comp_flow_steps(self):
        preset = self.flow_preset_var.get()
        start_zone = 2 if "2" in self.flow_start_var.get() else 1
        try:
            spd = max(30, min(280, int(float(self.flow_spd_var.get().strip()))))
        except ValueError:
            spd = 200
        try:
            dwell = max(0.2, min(5.0, float(self.flow_dwell_var.get().strip())))
        except ValueError:
            dwell = 0.8
        s_txt = self.flow_scale_var.get()
        scale = 0.5 if "0.5" in s_txt else (0.3 if "0.3" in s_txt else 1.0)

        def sc(mm: int) -> int:
            return max(20, int(round(mm * scale)))

        # Field coords (mm): origin bottom-left (0,0), X=right, Y=up; robot faces -Y (W=down, S=up, A=right, D=left)
        sx, sy = (150, 150) if start_zone == 1 else (150, 2250)
        steps = []
        cur = [sx, sy]

        def add_move(name: str, key: str, dist_mm: int, dx: int, dy: int, pause_s: float = 0.0):
            d = sc(dist_mm)
            nxt = [cur[0] + int(round(dx * scale)), cur[1] + int(round(dy * scale))]
            steps.append({
                "name": name,
                "kind": "motion",
                "cmd": f"MOVEC {key} {spd} {d}",
                "p0": tuple(cur),
                "p1": tuple(nxt),
                "dist_mm": d,
                "pause_s": pause_s,
            })
            cur[0], cur[1] = nxt

        def add_turn(name: str, ang_deg: int, pause_s: float = 0.3):
            steps.append({
                "name": name,
                "kind": "motion",
                "cmd": f"TURN {ang_deg}",
                "p0": tuple(cur),
                "p1": tuple(cur),
                "dist_mm": 0,
                "pause_s": pause_s,
            })

        if preset in ("batch1_loop", "full_2batch"):
            if start_zone == 1:
                add_move("离开启停区1(S上行) → 左侧二维码板(扫码)", "S", 1050, 0, 1050, dwell)
            else:
                add_move("离开启停区2(W下行) → 左侧二维码板(扫码)", "W", 1050, 0, -1050, dwell)

            add_move("沿横道右行(A/车左侧) → 场地中心", "A", 1050, 1050, 0, 0.2)
            add_move("沿纵道下行(W/车头) → 下方原料区(抓第1批)", "W", 900, 0, -900, dwell)
            add_move("纵道直上穿中心(S/车尾) → 上方粗加工区(放第1批)", "S", 1850, 0, 1850, dwell)
            add_move("纵道下行(W/车头) → 返回十字中心", "W", 950, 0, -950, 0.2)
            add_move("横道右行(A/车左侧) → 右侧暂存区(放第1批)", "A", 950, 950, 0, dwell)

            if preset == "full_2batch":
                add_move("横道左行(D/车右侧) → 返回十字中心", "D", 950, -950, 0, 0.2)
                add_move("纵道下行(W/车头) → 原料区(抓第2批)", "W", 900, 0, -900, dwell)
                add_move("纵道直上(S/车尾) → 粗加工区(放第2批)", "S", 1850, 0, 1850, dwell)
                add_move("纵道下行(W/车头) → 返回十字中心", "W", 950, 0, -950, 0.2)
                add_move("横道右行(A/车左侧) → 暂存区(第2批码垛)", "A", 950, 950, 0, dwell)

            add_move("横道贯通左行(D/车右侧) → 左侧灰道", "D", 2000, -2000, 0, 0.2)
            if start_zone == 1:
                add_move("左侧灰道下行(W) → 回到启停区1(左下)", "W", 1050, 0, -1050, 0.0)
            else:
                add_move("左侧灰道上行(S) → 回到启停区2(左上)", "S", 1050, 0, 1050, 0.0)
        else:
            # cross_diag_turn: tests cardinal, diagonal SA/SD, and IMU TURN 90/0 returning to start
            if start_zone == 1:
                add_move("出启停区1(S上行) → 左侧扫码位", "S", 1050, 0, 1050, dwell)
            else:
                add_move("出启停区2(W下行) → 左侧扫码位", "W", 1050, 0, -1050, dwell)
            add_move("横道右行(A) → 场地中心", "A", 1050, 1050, 0, 0.2)
            add_move("纵道下行(W) → 下方原料区前", "W", 900, 0, -900, dwell)
            add_move("左后斜移 SA 45° → 右侧暂存区前", "SA", 1343, 950, 950, dwell)
            add_move("右后斜移 SD 45° → 上方粗加工区前", "SD", 1343, -950, 950, dwell)
            add_turn("IMU 原地逆时针转 +90°", 90, 0.4)
            add_turn("IMU 原地回正到 0°", 0, 0.4)
            add_move("纵道下行(W) → 十字中心", "W", 950, 0, -950, 0.2)
            add_move("横道左行(D) → 左侧灰道", "D", 1050, -1050, 0, 0.2)
            if start_zone == 1:
                add_move("左侧灰道下行(W) → 回到启停区1(左下)", "W", 1050, 0, -1050, 0.0)
            else:
                add_move("左侧灰道上行(S) → 回到启停区2(左上)", "S", 1050, 0, 1050, 0.0)

        return steps, scale

    def _rebuild_flow_preview(self):
        if self.flow_running:
            return
        steps, scale = self._build_comp_flow_steps()
        self.flow_steps = steps
        preset_desc = {
            "batch1_loop": "单批校赛典型横移闭环 (出区→扫码→原料→粗加工→暂存→回区)",
            "full_2batch": "完整两批搬运全流程 (含第1+第2批+最终回出发区)",
            "cross_diag_turn": "直行+横移+45°斜移(SA/SD)+TURN 90°/0° 综合压测",
        }
        total_mm = sum(s["dist_mm"] for s in steps)
        self.flow_preset_lbl.config(
            text=f"{preset_desc.get(self.flow_preset_var.get(), '')} | 共 {len(steps)} 步 / {total_mm/1000.0:.2f} m"
        )

        self.flow_tree.delete(*self.flow_tree.get_children())
        for idx, st in enumerate(steps, 1):
            self.flow_tree.insert(
                "", tk.END, iid=str(idx - 1),
                values=(idx, st["name"], st["cmd"], "待执行", "--", "--"),
            )
        self._draw_flow_map(active_idx=-1)

    def _draw_flow_map(self, active_idx: int = -1):
        c = self.flow_canvas
        c.delete("all")
        W, H = 360, 360
        pad = 18
        span = W - 2 * pad
        # Map field [0..2400] -> canvas
        def pt(x_mm, y_mm):
            px = pad + (x_mm / 2400.0) * span
            py = H - pad - (y_mm / 2400.0) * span
            return px, py

        # Field base + gray lanes
        c.create_rectangle(pad, pad, W - pad, H - pad, fill="#f5f6fa", outline="#2c3e50", width=2)
        # Central gray cross (400mm wide at x=1200, y=1200)
        x0, y0 = pt(1000, 2400)
        x1, y1 = pt(1400, 0)
        c.create_rectangle(x0, y0, x1, y1, fill="#bdc3c7", outline="")
        x0, y0 = pt(0, 1400)
        x1, y1 = pt(2400, 1000)
        c.create_rectangle(x0, y0, x1, y1, fill="#bdc3c7", outline="")
        # Start zones 1 (bottom-left) & 2 (top-left)
        for lbl, zx0, zy0, zx1, zy1 in [
            ("启停1", 0, 300, 300, 0),
            ("启停2", 0, 2400, 300, 2100),
        ]:
            px0, py0 = pt(zx0, zy0)
            px1, py1 = pt(zx1, zy1)
            c.create_rectangle(px0, py0, px1, py1, fill="#2980b9", outline="#1a5276")
            c.create_text((px0 + px1) / 2, (py0 + py1) / 2, text=lbl, fill="white", font=("Microsoft YaHei UI", 8, "bold"))
        # Key zones (180° flipped field: 原料 bottom, 粗加工区 top, 暂存 right, 扫码 left)
        cx, cy = pt(1200, 150)
        c.create_oval(cx - 18, cy - 18, cx + 18, cy + 18, fill="#95a5a6", outline="#2c3e50")
        c.create_text(cx, cy, text="原料", font=("Microsoft YaHei UI", 7, "bold"))

        cx, cy = pt(1200, 2280)
        c.create_rectangle(cx - 38, cy - 11, cx + 38, cy + 11, fill="#d5dbdb", outline="#2c3e50")
        c.create_text(cx, cy, text="粗加工区", font=("Microsoft YaHei UI", 7, "bold"))

        cx, cy = pt(2280, 1200)
        c.create_rectangle(cx - 11, cy - 38, cx + 11, cy + 38, fill="#d5dbdb", outline="#2c3e50")
        c.create_text(cx, cy, text="暂\n存", font=("Microsoft YaHei UI", 7, "bold"))

        cx, cy = pt(80, 1200)
        c.create_rectangle(cx - 7, cy - 22, cx + 7, cy + 22, fill="#34495e", outline="")
        c.create_text(cx + 20, cy, text="扫码", font=("Microsoft YaHei UI", 7))

        # Robot axis hints in top/bottom margins
        c.create_text(W / 2, 9, text="↑ 车尾 (S)", fill="#7f8c8d", font=("Microsoft YaHei UI", 7))
        c.create_text(W / 2, H - 9, text="↓ 车头 (W)    ← D(右) | A(左) →", fill="#7f8c8d", font=("Microsoft YaHei UI", 7))

        # Draw planned and completed paths
        for i, st in enumerate(self.flow_steps):
            xA, yA = pt(*st["p0"])
            xB, yB = pt(*st["p1"])
            if xA == xB and yA == yB:
                continue
            if i < active_idx:
                c.create_line(xA, yA, xB, yB, fill="#27ae60", width=3, arrow=tk.LAST)
            elif i == active_idx:
                c.create_line(xA, yA, xB, yB, fill="#e67e22", width=3, arrow=tk.LAST)
            else:
                c.create_line(xA, yA, xB, yB, fill="#7f8c8d", width=1.5, dash=(4, 3), arrow=tk.LAST)

        if self.flow_steps:
            idx_pos = min(max(active_idx, 0), len(self.flow_steps) - 1)
            rx, ry = pt(*(self.flow_steps[idx_pos]["p1"] if active_idx >= 0 else self.flow_steps[0]["p0"]))
            c.create_oval(rx - 7, ry - 7, rx + 7, ry + 7, fill="#e74c3c", outline="white", width=2)
            # Small nose arrow showing W direction (facing down by default)
            c.create_line(rx, ry, rx, ry + 13, fill="#c0392b", width=2, arrow=tk.LAST)

    def _start_comp_flow(self):
        if self.ser is None:
            messagebox.showwarning("未连接", "请先在顶部连接底盘串口 (COM3)。")
            return
        if self.flow_running:
            return
        self._rebuild_flow_preview()
        if not self.flow_steps:
            return

        if not self.telem_var.get():
            self.telem_var.set(True)
            self._toggle_telem()

        self.flow_running = True
        self.flow_idx = -1
        self.flow_phase = "INIT"
        self.flow_last_err = ""
        self.flow_t0 = time.monotonic()
        self.flow_start_btn.config(state=tk.DISABLED)
        self.flow_stop_btn.config(state=tk.NORMAL)

        self._log("=== 一键启动校赛底盘路线联调 (仅动 1–4 底盘) ===\n", "ok")
        self.send_cmd("IMU ZERO")
        self.send_cmd("ARM")
        self.send_cmd("BEEP 80")
        self.flow_dwell_end = time.monotonic() + 0.35
        self.flow_after_id = self.after(60, self._tick_comp_flow)

    def _stop_comp_flow(self, reason: str, is_err: bool = False):
        if self.flow_after_id is not None:
            try:
                self.after_cancel(self.flow_after_id)
            except Exception:
                pass
            self.flow_after_id = None
        was_running = self.flow_running
        self.flow_running = False
        self.flow_phase = "IDLE"
        self.flow_start_btn.config(state=tk.NORMAL)
        self.flow_stop_btn.config(state=tk.DISABLED)
        if was_running:
            if self.ser is not None:
                self.send_cmd("VEL 0 0 0 0")
            self._log(f"--- 底盘流程结束: {reason} ---\n", "err" if is_err else "ok")
            self.flow_summary_lbl.config(text=reason)

    def _set_flow_row(self, idx: int, status: str = None, dt: str = None, yaw: str = None):
        iid = str(idx)
        if not self.flow_tree.exists(iid):
            return
        vals = list(self.flow_tree.item(iid, "values"))
        if status is not None:
            vals[3] = status
        if dt is not None:
            vals[4] = dt
        if yaw is not None:
            vals[5] = yaw
        self.flow_tree.item(iid, values=vals)
        self.flow_tree.see(iid)

    def _tick_comp_flow(self):
        if not self.flow_running:
            return
        if self.ser is None or self.last_state == "FAULT" or (
            self.flow_phase != "INIT" and self.last_state == "DISARMED"
        ):
            self._stop_comp_flow(f"中止: 状态={self.last_state}", is_err=True)
            return
        if self.flow_last_err and not self.flow_last_err.startswith("ERR DISARMED"):
            if 0 <= self.flow_idx < len(self.flow_steps):
                self._set_flow_row(self.flow_idx, status="✖ 异常")
            self._stop_comp_flow(f"下位机返回错误: {self.flow_last_err}", is_err=True)
            return

        now = time.monotonic()
        elapsed_total = now - self.flow_t0
        yaw_str = f"{float(self.telem.get('yaw', '0')):+.2f}°" if self.telem else "--"

        if self.flow_phase == "INIT":
            if now >= self.flow_dwell_end:
                self._advance_comp_step()
        elif self.flow_phase == "RUN_MOTION":
            if self.last_state == "BUSY":
                self.flow_saw_busy = True
            st_dt = now - self.flow_step_t0
            self._set_flow_row(self.flow_idx, dt=f"{st_dt:.1f}s", yaw=yaw_str)
            done = (self.flow_saw_busy and self.last_state == "ARMED") or (
                not self.flow_saw_busy and st_dt >= 0.65 and self.last_state == "ARMED"
            )
            if done:
                self._set_flow_row(self.flow_idx, status="✔ 完成", dt=f"{st_dt:.1f}s", yaw=yaw_str)
                pause_s = self.flow_steps[self.flow_idx]["pause_s"]
                if pause_s > 0.0:
                    self.flow_phase = "WAIT_DWELL"
                    self.flow_dwell_end = now + pause_s
                else:
                    self._advance_comp_step()
            elif st_dt > 25.0:
                self._set_flow_row(self.flow_idx, status="✖ 超时")
                self._stop_comp_flow("单步运行超时", is_err=True)
                return
        elif self.flow_phase == "WAIT_DWELL":
            if now >= self.flow_dwell_end:
                self._advance_comp_step()

        if self.flow_running:
            step_name = self.flow_steps[self.flow_idx]["name"] if 0 <= self.flow_idx < len(self.flow_steps) else "准备中"
            done_mm = sum(s["dist_mm"] for s in self.flow_steps[:max(0, self.flow_idx)])
            self.flow_summary_lbl.config(
                text=f"运行中 [{max(0, self.flow_idx + 1)}/{len(self.flow_steps)}] {step_name}\n"
                     f"累计里程: {done_mm/1000.0:.2f} m | 总用时: {elapsed_total:.1f} s | 实时 Yaw: {yaw_str}"
            )
            self.flow_after_id = self.after(60, self._tick_comp_flow)

    def _advance_comp_step(self):
        self.flow_idx += 1
        if self.flow_idx >= len(self.flow_steps):
            total_t = time.monotonic() - self.flow_t0
            total_m = sum(s["dist_mm"] for s in self.flow_steps) / 1000.0
            yaw_str = f"{float(self.telem.get('yaw', '0')):+.2f}°" if self.telem else "--"
            self.send_cmd("BEEP 180")
            self._draw_flow_map(active_idx=len(self.flow_steps))
            self._stop_comp_flow(
                f"全部 {len(self.flow_steps)} 步完成! 总里程 {total_m:.2f} m | 总用时 {total_t:.1f} s | 终点 Yaw: {yaw_str}"
            )
            return

        st = self.flow_steps[self.flow_idx]
        self.flow_phase = "RUN_MOTION"
        self.flow_step_t0 = time.monotonic()
        self.flow_saw_busy = False
        self.flow_last_err = ""
        self._set_flow_row(self.flow_idx, status="▶ 运行中", dt="0.0s")
        self._draw_flow_map(active_idx=self.flow_idx)
        self.send_cmd(st["cmd"])

    # -------------------------------------------------------------------------
    # Tab 7: Tower Crane Dynamic Endpoint & Range Measurement Wizard
    # -------------------------------------------------------------------------
    def _build_tab_crane_range_test(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="7. 塔吊活动范围测试")

        ctrl = ttk.LabelFrame(
            tab,
            text="塔吊实际活动范围测量向导 (步长随时可调 · 用相对点动测真实极限 · 端点自动写入 crane_range_record.json/.txt)",
            padding=7,
        )
        ctrl.pack(fill=tk.X, pady=(0, 6))

        # Row 1: Preparation + Dynamic Step Sizes (defaults matching Tab 2: 30 / 4 / 4.7 / 50)
        r1 = ttk.Frame(ctrl)
        r1.pack(fill=tk.X, pady=2)
        ttk.Button(r1, text="① 解锁 ARM", command=lambda: self.send_cmd("ARM")).pack(side=tk.LEFT, padx=2)
        ttk.Button(r1, text="② 设当前为零点 (ZERO)", command=self._crane_test_set_zero).pack(side=tk.LEFT, padx=2)
        ttk.Button(r1, text="🔓 解除堵转(0x0E)", command=lambda: self.send_cmd("CRANE UNSTALL")).pack(side=tk.LEFT, padx=2)
        ttk.Separator(r1, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        ttk.Label(r1, text="动态步长(随时可改):", font=("Microsoft YaHei UI", 8, "bold")).pack(side=tk.LEFT)
        self.cr_test_step_yaw_var = tk.StringVar(value="30")
        self.cr_test_step_r_var = tk.StringVar(value="4")
        self.cr_test_step_z_var = tk.StringVar(value="4.7")
        self.cr_test_step_claw_var = tk.StringVar(value="50")
        for lbl_s, sv in [
            ("Yaw(°):", self.cr_test_step_yaw_var),
            ("R(mm):", self.cr_test_step_r_var),
            ("Z(mm):", self.cr_test_step_z_var),
            ("爪(us):", self.cr_test_step_claw_var),
        ]:
            ttk.Label(r1, text=lbl_s).pack(side=tk.LEFT, padx=(6, 1))
            ttk.Entry(r1, textvariable=sv, width=5, justify=tk.CENTER).pack(side=tk.LEFT, padx=1)

        ttk.Label(r1, text="自动间隔(s):").pack(side=tk.LEFT, padx=(8, 1))
        self.cr_test_dwell_var = tk.StringVar(value="0.4")
        ttk.Entry(r1, textvariable=self.cr_test_dwell_var, width=4, justify=tk.CENTER).pack(side=tk.LEFT, padx=1)
        ttk.Button(r1, text="同步Tab2步长", width=11, command=self._sync_crane_test_steps_from_tab2).pack(side=tk.LEFT, padx=(6, 2))
        ttk.Button(r1, text="重置全部测试", width=11, command=self._reset_crane_wizard).pack(side=tk.RIGHT, padx=2)

        # Row 2: Active Stage Banner + Quick Step Pills + Core Action Buttons
        r2 = ttk.Frame(ctrl)
        r2.pack(fill=tk.X, pady=(5, 2))
        self.cr_stage_banner_lbl = ttk.Label(
            r2, text="当前项 [1/12]: --", font=("Microsoft YaHei UI", 9, "bold"), foreground="#1a5276"
        )
        self.cr_stage_banner_lbl.pack(side=tk.LEFT, padx=(2, 8))

        self.cr_quick_step_frame = ttk.Frame(r2)
        self.cr_quick_step_frame.pack(side=tk.LEFT, padx=4)

        tk.Button(
            r2, text="⚡ 塔吊急停", bg="#c0392b", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=2,
            command=self._crane_test_estop,
        ).pack(side=tk.RIGHT, padx=2)

        r3 = ttk.Frame(ctrl)
        r3.pack(fill=tk.X, pady=(4, 1))
        self.cr_fwd_btn = tk.Button(
            r3, text="▶ 按当前步长前进一步", bg="#2980b9", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=3,
            command=lambda: self._crane_wizard_step(+1),
        )
        self.cr_fwd_btn.pack(side=tk.LEFT, padx=2)

        self.cr_back_btn = tk.Button(
            r3, text="◀ 回退一步", bg="#5d6d7e", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=8, pady=3,
            command=lambda: self._crane_wizard_step(-1),
        )
        self.cr_back_btn.pack(side=tk.LEFT, padx=2)

        self.cr_auto_btn = tk.Button(
            r3, text="⏩ 自动渐进(到极限点停)", bg="#16a085", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=9, pady=3,
            command=self._crane_wizard_start_auto,
        )
        self.cr_auto_btn.pack(side=tk.LEFT, padx=2)

        self.cr_goto_prev_btn = tk.Button(
            r3, text="🎯 直达上次(无记录)", bg="#8e44ad", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=8, pady=3,
            command=self._crane_wizard_goto_last_recorded,
        )
        self.cr_goto_prev_btn.pack(side=tk.LEFT, padx=2)

        self.cr_stop_btn = tk.Button(
            r3, text="⏹ 停住", bg="#e67e22", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=8, pady=3,
            command=lambda: self._stop_crane_test("已停住，可微调步长或确认记录端点", send_stop=True),
            state=tk.DISABLED,
        )
        self.cr_stop_btn.pack(side=tk.LEFT, padx=2)

        ttk.Separator(r3, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        self.cr_confirm_btn = tk.Button(
            r3, text="✅ 到端点! 自动记录并进下一项", bg="#27ae60", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=3,
            command=self._crane_wizard_confirm_endpoint,
        )
        self.cr_confirm_btn.pack(side=tk.LEFT, padx=2)

        self.cr_skip_btn = tk.Button(
            r3, text="⏭ 跳过本项", bg="#7f8c8d", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=8, pady=3,
            command=self._crane_wizard_skip_stage,
        )
        self.cr_skip_btn.pack(side=tk.LEFT, padx=2)

        # Body: left 12-stage endpoint wizard table, right live polar + confirmed range + extra marks
        body = ttk.Frame(tab)
        body.pack(fill=tk.BOTH, expand=True)

        left = ttk.LabelFrame(
            body,
            text="12 项活动端点测量向导 (点击任意行可切换测试项 · 若实际行程更小直接点「✅ 到端点」或「⏭ 跳过」)",
            padding=6,
        )
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        cols = ("idx", "name", "axis_dir", "ref", "status", "recorded")
        self.cr_test_tree = ttk.Treeview(left, columns=cols, show="headings", height=15)
        for c, title, w in [
            ("idx", "#", 28),
            ("name", "测量项与安全提示", 220),
            ("axis_dir", "控制轴/方向", 88),
            ("ref", "理论参考", 78),
            ("status", "状态", 82),
            ("recorded", "实测记录端点 (0x36)", 165),
        ]:
            self.cr_test_tree.heading(c, text=title)
            self.cr_test_tree.column(c, width=w, anchor=tk.W if c in ("name", "recorded") else tk.CENTER)
        vsb = ttk.Scrollbar(left, orient=tk.VERTICAL, command=self.cr_test_tree.yview)
        self.cr_test_tree.configure(yscrollcommand=vsb.set)
        self.cr_test_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)
        self.cr_test_tree.bind("<<TreeviewSelect>>", self._on_crane_stage_select)

        right = ttk.Frame(body, width=420)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        vis_box = ttk.LabelFrame(right, text="塔吊俯视极坐标工作空间 & Z 高度条 (实时 0x36)", padding=3)
        vis_box.pack(fill=tk.X, pady=(0, 4))
        self.cr_test_canvas = tk.Canvas(vis_box, width=406, height=195, bg="#181c24")
        self.cr_test_canvas.pack()

        env_box = ttk.LabelFrame(right, text="自动实测端点 & 总行程 (每步自动保存 crane_range_record.json/.txt)", padding=5)
        env_box.pack(fill=tk.X, pady=(0, 4))
        self.cr_env_lbl = ttk.Label(
            env_box,
            text=(
                "5号 Yaw : 端点  --  ~  -- °  | 总行程  -- °\n"
                "6号 伸缩R: 端点  --  ~  -- mm | 总行程  -- mm\n"
                "7号 升降Z: 端点  --  ~  -- mm | 总行程  -- mm\n"
                "U23 夹爪 : 端点  --  ~  -- us | 总行程  -- us"
            ),
            font=("Consolas", 8, "bold"),
            foreground="#2c3e50",
            justify=tk.LEFT,
        )
        self.cr_env_lbl.pack(anchor=tk.W, pady=(0, 3))

        self.cr_test_summary_lbl = ttk.Label(
            env_box,
            text="自动写入路径: movecar2/crane_range_record.json (测完直接让我读此文件即可)",
            font=("Microsoft YaHei UI", 8),
            foreground="#2980b9",
            justify=tk.LEFT,
            wraplength=400,
        )
        self.cr_test_summary_lbl.pack(anchor=tk.W, pady=(0, 4))

        env_btns = ttk.Frame(env_box)
        env_btns.pack(fill=tk.X)
        self.cr_autosave_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(env_btns, text="自动写文件", variable=self.cr_autosave_var).pack(side=tk.LEFT)
        ttk.Button(env_btns, text="清空包络", width=8, command=self._reset_crane_env).pack(side=tk.LEFT, padx=2)
        ttk.Button(env_btns, text="写入Tab2软限位", width=13, command=self._apply_env_to_limits).pack(side=tk.LEFT, padx=2)
        ttk.Button(env_btns, text="💾 另存报告", width=10, command=self._export_crane_record).pack(side=tk.RIGHT, padx=2)

        # Extra key-point bookmarking (optional工位补充记点)
        mark_box = ttk.LabelFrame(right, text="额外补充标定点 (可选: 托盘/圆环/桌面等)", padding=4)
        mark_box.pack(fill=tk.BOTH, expand=True)

        mr1 = ttk.Frame(mark_box)
        mr1.pack(fill=tk.X, pady=(0, 3))
        self.cr_mark_label_var = tk.StringVar(value="Z地面抓取位")
        ttk.Combobox(
            mr1,
            textvariable=self.cr_mark_label_var,
            values=[
                "Z地面抓取位", "Z抵托盘零点", "托盘1", "托盘2", "托盘3",
                "1号环", "2号环", "3号环", "转盘S1", "转盘S3", "自定义点",
            ],
            width=13,
        ).pack(side=tk.LEFT, padx=(0, 3))
        ttk.Button(mr1, text="📌 记当前位置", width=13, command=self._mark_crane_point).pack(side=tk.LEFT, padx=2)
        ttk.Button(mr1, text="删末条", width=7, command=self._del_last_crane_mark).pack(side=tk.LEFT, padx=2)

        mcols = ("lbl", "y", "r", "z", "cl")
        self.cr_mark_tree = ttk.Treeview(mark_box, columns=mcols, show="headings", height=3)
        for mc, mt, mw in [("lbl", "补充点位", 95), ("y", "Yaw°", 62), ("r", "R mm", 62), ("z", "Z mm", 62), ("cl", "爪us", 56)]:
            self.cr_mark_tree.heading(mc, text=mt)
            self.cr_mark_tree.column(mc, width=mw, anchor=tk.W if mc == "lbl" else tk.CENTER)
        msb = ttk.Scrollbar(mark_box, orient=tk.VERTICAL, command=self.cr_mark_tree.yview)
        self.cr_mark_tree.configure(yscrollcommand=msb.set)
        self.cr_mark_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        msb.pack(side=tk.RIGHT, fill=tk.Y)

        self._reset_crane_wizard()

    def _build_crane_stages(self):
        return [
            {"key": "z_min",    "kind": "endpoint", "axis": "z",    "dir": -1, "ref": -64.0,  "unit": "mm", "need_safe_z": False,
             "name": "测 7号 Z 最顶端点 (软限-64mm,离-68近极限留4mm)", "dir_lbl": "Z - 上升↑"},
            {"key": "yaw_work", "kind": "transit",  "axis": "yaw",  "dir": -1, "ref": -160.0, "unit": "°",  "need_safe_z": True,
             "name": "转至工作侧悬空 (-160°避开托盘与车尾)", "dir_lbl": "Yaw - ↺"},
            {"key": "r_out",    "kind": "transit",  "axis": "r",    "dir": +1, "ref": 75.0,   "unit": "mm", "need_safe_z": True,
             "name": "R 伸出≥68mm避开底盘上板 (准备测Z最底)", "dir_lbl": "R + 伸出"},
            {"key": "z_max",    "kind": "endpoint", "axis": "z",    "dir": +1, "ref": 95.0,   "unit": "mm", "need_safe_z": False,
             "name": "测 7号 Z 最底端点 (工作侧往下至地面/限位)", "dir_lbl": "Z + 下降↓"},
            {"key": "z_up",     "kind": "transit",  "axis": "z",    "dir": -1, "ref": -60.0,  "unit": "mm", "need_safe_z": False,
             "name": "Z 升回安全顶 (-60mm, 准备测 R & Yaw)", "dir_lbl": "Z - 上升↑"},
            {"key": "r_min",    "kind": "endpoint", "axis": "r",    "dir": -1, "ref": 0.0,    "unit": "mm", "need_safe_z": True,
             "name": "测 6号 R 缩回端点 (往里缩至限位)", "dir_lbl": "R - 缩回"},
            {"key": "r_max",    "kind": "endpoint", "axis": "r",    "dir": +1, "ref": 142.0,  "unit": "mm", "need_safe_z": True,
             "name": "测 6号 R 伸出端点 (往外伸至限位)", "dir_lbl": "R + 伸出"},
            {"key": "r_back",   "kind": "transit",  "axis": "r",    "dir": -1, "ref": 0.0,    "unit": "mm", "need_safe_z": True,
             "name": "R 缩回安全位 (准备双向测 Yaw)", "dir_lbl": "R - 缩回"},
            {"key": "yaw_min",  "kind": "endpoint", "axis": "yaw",  "dir": -1, "ref": -280.0, "unit": "°",  "need_safe_z": True,
             "name": "测 5号 Yaw 负向极限 (注意线束拉紧)", "dir_lbl": "Yaw - ↺"},
            {"key": "yaw_max",  "kind": "endpoint", "axis": "yaw",  "dir": +1, "ref": 115.0,  "unit": "°",  "need_safe_z": True,
             "name": "测 5号 Yaw 正向极限 (约+120°线束约束)", "dir_lbl": "Yaw + ↻"},
            {"key": "claw_min", "kind": "endpoint", "axis": "claw", "dir": -1, "ref": 1479.0, "unit": "us", "need_safe_z": False,
             "name": "测夹爪 夹紧极限 (ZP25S 实测 1479us)", "dir_lbl": "爪 - 夹紧"},
            {"key": "claw_max", "kind": "endpoint", "axis": "claw", "dir": +1, "ref": 2100.0, "unit": "us", "need_safe_z": False,
             "name": "测夹爪 大张极限 (ZP25S 实测 2100us)", "dir_lbl": "爪 + 张开"},
        ]

    def _load_prev_crane_records(self):
        """Load previously recorded stage/endpoint positions from crane_range_record.json if present."""
        if not os.path.exists(self.cr_record_json_path):
            return
        try:
            with open(self.cr_record_json_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            eps = data.get("confirmed_endpoints") or {}
            for k, info in eps.items():
                if isinstance(info, dict) and info.get("value") is not None:
                    self.cr_prev_stage_vals[k] = float(info["value"])
            spos = data.get("stage_positions") or {}
            for k, val in spos.items():
                if val is not None:
                    self.cr_prev_stage_vals[k] = float(val)
        except Exception:
            pass

    def _get_last_recorded_val_for_stage(self, st: dict):
        """Return last recorded target value for this stage (current session -> disk -> derived safe fallback)."""
        key = st["key"]
        if key in self.cr_endpoints and self.cr_endpoints[key].get("value") is not None:
            return float(self.cr_endpoints[key]["value"])
        if key in self.cr_prev_stage_vals:
            return float(self.cr_prev_stage_vals[key])
        if key == "z_up":
            z_lo = self.cr_endpoints.get("z_min", {}).get("value", self.cr_prev_stage_vals.get("z_min"))
            if z_lo is not None:
                return round(float(z_lo) + 2.0, 2)
        if key == "r_back":
            r_lo = self.cr_endpoints.get("r_min", {}).get("value", self.cr_prev_stage_vals.get("r_min"))
            if r_lo is not None:
                return round(float(r_lo) + 2.0, 2)
        return None

    def _reset_crane_wizard(self):
        if self.cr_test_running:
            self._stop_crane_test("已重置向导", send_stop=True)
        # Preserve any confirmed positions in cr_prev_stage_vals so "直达上次记录" keeps working across resets!
        for k, info in self.cr_endpoints.items():
            if info.get("value") is not None:
                self.cr_prev_stage_vals[k] = float(info["value"])
        self._load_prev_crane_records()
        self.cr_stages = self._build_crane_stages()
        self.cr_endpoints = {}
        self.cr_stage_idx = 0
        self.cr_test_tree.delete(*self.cr_test_tree.get_children())
        for i, st in enumerate(self.cr_stages):
            ref_txt = f"{self._fmt_num(st['ref'])}{st['unit']}"
            st["status"] = "待测量"
            prev_v = self._get_last_recorded_val_for_stage(st)
            st["recorded_str"] = f"上次 {self._fmt_num(prev_v)}{st['unit']}" if prev_v is not None else "--"
            self.cr_test_tree.insert(
                "", tk.END, iid=str(i),
                values=(i + 1, st["name"], st["dir_lbl"], ref_txt, st["status"], st["recorded_str"]),
            )
        self._select_crane_stage(0)
        self._refresh_crane_range_display()

    def _sync_crane_test_steps_from_tab2(self):
        self.cr_test_step_yaw_var.set(self.step_yaw_var.get().strip() or "30")
        self.cr_test_step_r_var.set(self.step_r_var.get().strip() or "4")
        self.cr_test_step_z_var.set(self.step_z_var.get().strip() or "4.7")
        self.cr_test_step_claw_var.set(self.step_claw_var.get().strip() or "50")
        self._log("[同步] 已从 Tab2 同步四轴步长\n", "ok")

    def _crane_test_set_zero(self):
        self.send_cmd("CRANE ZERO")
        self._reset_crane_env()
        self._autosave_crane_record(silent=True)

    def _get_live_step_for_axis(self, axis: str) -> float:
        cfg = {
            "yaw":  (self.cr_test_step_yaw_var,  30.0, 0.5, 180.0),
            "r":    (self.cr_test_step_r_var,     4.0, 0.2, 100.0),
            "z":    (self.cr_test_step_z_var,     4.7, 0.2, 100.0),
            "claw": (self.cr_test_step_claw_var, 50.0, 5.0, 500.0),
        }
        var, default, lo, hi = cfg[axis]
        try:
            v = abs(float(var.get().strip()))
            return max(lo, min(hi, v))
        except ValueError:
            var.set(self._fmt_num(default))
            return default

    def _select_crane_stage(self, idx: int):
        if not self.cr_stages:
            return
        idx = max(0, min(len(self.cr_stages) - 1, idx))
        self.cr_stage_idx = idx
        st = self.cr_stages[idx]
        if self.cr_test_tree.exists(str(idx)):
            self.cr_test_tree.selection_set(str(idx))
            self.cr_test_tree.see(str(idx))

        # Dynamic reference hint (uses measured z_min / r_min when already measured!)
        ref_v = st["ref"]
        if st["key"] == "z_up" and "z_min" in self.cr_endpoints:
            ref_v = round(self.cr_endpoints["z_min"]["value"] + 2.0, 1)
        elif st["key"] == "r_back" and "r_min" in self.cr_endpoints:
            ref_v = round(self.cr_endpoints["r_min"]["value"] + 2.0, 1)

        self.cr_stage_banner_lbl.config(
            text=f"当前 [{idx + 1}/{len(self.cr_stages)}] {st['name']} | 方向:{st['dir_lbl']} (参考:{self._fmt_num(ref_v)}{st['unit']})"
        )
        self.cr_fwd_btn.config(text=f"▶ 步进 ({st['dir_lbl']})")
        self.cr_confirm_btn.config(
            text="✅ 到端点! 记录并下一项" if st["kind"] == "endpoint" else "✅ 到位! 进入下一项"
        )
        prev_v = self._get_last_recorded_val_for_stage(st)
        if prev_v is not None:
            self.cr_goto_prev_btn.config(text=f"🎯 直达上次({self._fmt_num(prev_v)}{st['unit']})")
        else:
            self.cr_goto_prev_btn.config(text="🎯 直达上次(无记录)")

        # Rebuild quick step pills for active axis
        for w in self.cr_quick_step_frame.winfo_children():
            w.destroy()
        axis = st["axis"]
        pills = {
            "z":    ("Z快选:", [0.5, 1, 2, 5, 10, 20], self.cr_test_step_z_var),
            "r":    ("R快选:", [1, 2, 4, 10, 20],     self.cr_test_step_r_var),
            "yaw":  ("Yaw快选:", [2, 5, 15, 30, 45],  self.cr_test_step_yaw_var),
            "claw": ("爪快选:", [10, 25, 50, 100],    self.cr_test_step_claw_var),
        }
        p_lbl, p_vals, p_var = pills[axis]
        ttk.Label(self.cr_quick_step_frame, text=p_lbl, font=("Microsoft YaHei UI", 8)).pack(side=tk.LEFT, padx=(0, 2))
        for pv in p_vals:
            ttk.Button(
                self.cr_quick_step_frame, text=self._fmt_num(pv), width=4,
                command=lambda v=pv, tv=p_var: tv.set(self._fmt_num(v)),
            ).pack(side=tk.LEFT, padx=1)

    def _on_crane_stage_select(self, _event=None):
        if self.cr_test_running:
            return
        sel = self.cr_test_tree.selection()
        if sel:
            try:
                idx = int(sel[0])
                if idx != self.cr_stage_idx:
                    self._select_crane_stage(idx)
            except ValueError:
                pass

    def _crane_test_estop(self):
        self._stop_crane_test("已触发塔吊急停", is_err=True, send_stop=True)

    def _crane_wizard_check_ready(self) -> bool:
        if self.ser is None:
            messagebox.showwarning("未连接", "请先在顶部连接串口。")
            return False
        if not self.telem_var.get():
            self.telem_var.set(True)
            self._toggle_telem()
        if self.last_state == "DISARMED":
            self.send_cmd("ARM")
        return True

    def _crane_wizard_send_one_step(self, dir_mult: int) -> bool:
        """Send one relative step along active stage axis using CURRENT live step size!"""
        st = self.cr_stages[self.cr_stage_idx]
        axis = st["axis"]
        step = self._get_live_step_for_axis(axis)
        sign = st["dir"] * dir_mult

        # Anti-tray-collision guard before any Yaw rotation!
        if axis == "yaw" and self.telem:
            ce = int(self.telem.get("ce", "0"))
            if (ce & 4) and ("cz" in self.telem):
                try:
                    cur_z = float(self.telem["cz"])
                    if cur_z > -15.0:
                        self._stop_crane_test(
                            f"防撞托盘拦截: 当前 7号 Z={cur_z:.1f}mm (> -15mm)，请先完成第1项将 Z 抬到 -15mm 以上再转 Yaw！",
                            is_err=True, send_stop=False,
                        )
                        return False
                except ValueError:
                    pass

        self.cr_test_last_delta = step
        if axis == "claw":
            cur_us = float(self.telem.get("cl", self.claw_var.get())) if self.telem else float(self.claw_var.get())
            new_us = int(round(max(500.0, min(2500.0, cur_us + sign * step))))
            self.claw_var.set(new_us)
            self.claw_lbl.config(text=f"{new_us} us")
            self.send_cmd(f"CRANE CLAW {new_us}")
            return True

        code_map = {"yaw": "Y", "r": "R", "z": "Z"}
        delta = sign * step
        self.send_cmd(f"CRANE REL {code_map[axis]} {self._fmt_num(delta)}")
        return True

    def _crane_wizard_step(self, dir_mult: int):
        if self.cr_test_running:
            self._log("[提示] 当前步仍在执行中，请稍候或点「⏹ 停住」。\n", "tx")
            return
        if not self._crane_wizard_check_ready():
            return
        self.cr_test_running = True
        self.cr_test_auto = False
        self.cr_test_phase = "WAIT_MOTION"
        self.cr_test_step_t0 = time.monotonic()
        self.cr_test_saw_busy = False
        self.cr_test_last_err = ""
        self._set_wizard_btns(running=True)
        if not self._crane_wizard_send_one_step(dir_mult):
            return
        self._update_stage_row(self.cr_stage_idx, status="▶ 步进中")
        self.cr_test_after_id = self.after(50, self._tick_crane_test)

    def _crane_wizard_start_auto(self):
        if self.cr_test_running:
            return
        if not self._crane_wizard_check_ready():
            return
        self.cr_test_running = True
        self.cr_test_auto = True
        self.cr_test_phase = "WAIT_MOTION"
        self.cr_test_step_t0 = time.monotonic()
        self.cr_test_saw_busy = False
        self.cr_test_last_err = ""
        self._set_wizard_btns(running=True)
        if not self._crane_wizard_send_one_step(+1):
            return
        self._update_stage_row(self.cr_stage_idx, status="⏩ 自动步进")
        self.cr_test_after_id = self.after(50, self._tick_crane_test)

    def _crane_wizard_goto_last_recorded(self):
        """Move current stage's axis directly to its last recorded position using safe single-axis CRANE REL."""
        if self.cr_test_running:
            self._log("[提示] 当前步仍在执行中，请稍候或点「⏹ 停住」。\n", "tx")
            return
        if not self._crane_wizard_check_ready():
            return
        st = self.cr_stages[self.cr_stage_idx]
        axis = st["axis"]
        target_v = self._get_last_recorded_val_for_stage(st)
        if target_v is None:
            self._log(f"[提示] 当前项「{st['name']}」暂无上次记录位置。\n", "err")
            self.cr_test_summary_lbl.config(text=f"当前项「{st['name']}」暂无上次记录位置，请先步进测量。")
            return

        # Anti-tray-collision guard before any Yaw rotation!
        if axis == "yaw" and self.telem:
            ce = int(self.telem.get("ce", "0"))
            if (ce & 4) and ("cz" in self.telem):
                try:
                    cur_z = float(self.telem["cz"])
                    if cur_z > -15.0:
                        self._stop_crane_test(
                            f"防撞托盘拦截: 当前 7号 Z={cur_z:.1f}mm (> -15mm)，禁止直达 Yaw！请先抬高 Z。",
                            is_err=True, send_stop=False,
                        )
                        return
                except ValueError:
                    pass

        if axis == "claw":
            new_us = int(round(max(500.0, min(2500.0, target_v))))
            self.claw_var.set(new_us)
            self.claw_lbl.config(text=f"{new_us} us")
            self.cr_test_running = True
            self.cr_test_auto = False
            self.cr_test_phase = "WAIT_MOTION"
            self.cr_test_step_t0 = time.monotonic()
            self.cr_test_saw_busy = False
            self.cr_test_last_delta = 50.0
            self.cr_test_last_err = ""
            self._set_wizard_btns(running=True)
            self.send_cmd(f"CRANE CLAW {new_us}")
            self._update_stage_row(self.cr_stage_idx, status="🎯 直达中")
            self.cr_test_after_id = self.after(50, self._tick_crane_test)
            return

        cur_v = self._get_current_axis_val(axis)
        if cur_v is None:
            messagebox.showwarning("无 0x36 回读", "尚未收到该轴的 0x36 实时位置，无法计算直达位移。")
            return
        delta = target_v - cur_v
        if abs(delta) < 0.05:
            self._log(f"[🎯 直达上次] {axis.upper()} 当前({self._fmt_num(cur_v)}{st['unit']}) 已在上次记录位置附近，无需移动。\n", "ok")
            self.cr_test_summary_lbl.config(text=f"已在上次记录位置 ({self._fmt_num(target_v)}{st['unit']}) 附近。")
            return
        max_step = 360.0 if axis == "yaw" else 200.0
        delta = max(-max_step, min(max_step, delta))

        code_map = {"yaw": "Y", "r": "R", "z": "Z"}
        self.cr_test_running = True
        self.cr_test_auto = False
        self.cr_test_phase = "WAIT_MOTION"
        self.cr_test_step_t0 = time.monotonic()
        self.cr_test_saw_busy = False
        self.cr_test_last_delta = abs(delta)
        self.cr_test_last_err = ""
        self._set_wizard_btns(running=True)
        self._log(
            f"[🎯 直达上次] {st['key']}: {self._fmt_num(cur_v)} → {self._fmt_num(target_v)}{st['unit']} "
            f"(CRANE REL {code_map[axis]} {self._fmt_num(delta)})\n",
            "ok",
        )
        self.send_cmd(f"CRANE REL {code_map[axis]} {self._fmt_num(delta)}")
        self._update_stage_row(self.cr_stage_idx, status="🎯 直达中")
        self.cr_test_after_id = self.after(50, self._tick_crane_test)

    def _set_wizard_btns(self, running: bool):
        st_idle = tk.DISABLED if running else tk.NORMAL
        if hasattr(self, "cr_fwd_btn"):
            self.cr_fwd_btn.config(state=st_idle)
            self.cr_back_btn.config(state=st_idle)
            self.cr_auto_btn.config(state=st_idle)
            self.cr_goto_prev_btn.config(state=st_idle)
            self.cr_confirm_btn.config(state=st_idle)
            self.cr_skip_btn.config(state=st_idle)
            self.cr_stop_btn.config(state=tk.NORMAL if running else tk.DISABLED)

    def _stop_crane_test(self, reason: str, is_err: bool = False, send_stop: bool = False):
        if self.cr_test_after_id is not None:
            try:
                self.after_cancel(self.cr_test_after_id)
            except Exception:
                pass
            self.cr_test_after_id = None
        was_running = self.cr_test_running
        self.cr_test_running = False
        self.cr_test_auto = False
        self.cr_test_phase = "IDLE"
        self._set_wizard_btns(running=False)
        if send_stop and self.ser is not None:
            self.send_cmd("CRANE STOP")
        if was_running or is_err:
            self._log(f"--- 塔吊测量向导: {reason} ---\n", "err" if is_err else "ok")
            if hasattr(self, "cr_test_summary_lbl"):
                self.cr_test_summary_lbl.config(text=reason)
            if self.cr_autosave_var.get() and hasattr(self, "cr_env_lbl"):
                self._autosave_crane_record(silent=True)

    def _get_current_axis_val(self, axis: str):
        if axis == "claw":
            raw = self.telem.get("cl") if self.telem else str(self.claw_var.get())
            try:
                return float(raw)
            except (TypeError, ValueError):
                return float(self.claw_var.get())
        key_map = {"yaw": "cy", "r": "cr_r", "z": "cz"}
        if not self.telem or key_map[axis] not in self.telem:
            return None
        try:
            return float(self.telem[key_map[axis]])
        except ValueError:
            return None

    def _crane_wizard_confirm_endpoint(self):
        """Record live 0x36 reading as official endpoint of current stage, auto-save JSON/TXT, and advance!"""
        if self.cr_test_running:
            self._stop_crane_test("停止步进并记录端点", send_stop=True)
        st = self.cr_stages[self.cr_stage_idx]
        axis = st["axis"]
        val = self._get_current_axis_val(axis)
        if val is None:
            messagebox.showwarning("无 0x36 回读", "尚未收到该轴的 0x36 实时位置，请先连接串口并开启 10Hz 遥测。")
            return

        snap = {
            "key": st["key"],
            "name": st["name"],
            "axis": axis,
            "value": round(val, 2),
            "unit": st["unit"],
            "yaw": self._get_current_axis_val("yaw"),
            "r": self._get_current_axis_val("r"),
            "z": self._get_current_axis_val("z"),
            "claw": self._get_current_axis_val("claw"),
            "time": time.strftime("%H:%M:%S"),
        }
        rec_txt = f"{self._fmt_num(val)}{st['unit']}"
        self.cr_prev_stage_vals[st["key"]] = round(val, 2)
        if st["kind"] == "endpoint":
            self.cr_endpoints[st["key"]] = snap
            st["status"] = "✔ 已记录"
            st["recorded_str"] = f"{rec_txt} (Y={snap['yaw']} R={snap['r']} Z={snap['z']})"
            self._log(f"[✅ 记录端点] {st['key']} ({st['name']}) = {rec_txt}\n", "ok")
        else:
            st["status"] = "✔ 已到位"
            st["recorded_str"] = f"到位 {rec_txt}"
            self._log(f"[✔ 过渡到位] {st['name']} = {rec_txt}\n", "ok")

        self._update_stage_row(self.cr_stage_idx, status=st["status"], recorded=st["recorded_str"])
        self._refresh_crane_range_display()
        if self.cr_autosave_var.get():
            self._autosave_crane_record(silent=True)

        if self.cr_stage_idx + 1 < len(self.cr_stages):
            self._select_crane_stage(self.cr_stage_idx + 1)
            self.cr_test_summary_lbl.config(
                text=f"已记录 {st['key']}={rec_txt} 并自动保存 → 已切到下一项 [{self.cr_stage_idx + 1}/{len(self.cr_stages)}]"
            )
        else:
            self._autosave_crane_record(silent=False)
            self.cr_test_summary_lbl.config(
                text=f"全部 12 项已完成并自动保存到 crane_range_record.json！现在直接通知我读文件即可。"
            )

    def _crane_wizard_skip_stage(self):
        """Skip current stage without recording an endpoint and advance to next stage."""
        if self.cr_test_running:
            self._stop_crane_test("跳过当前项", send_stop=True)
        st = self.cr_stages[self.cr_stage_idx]
        st["status"] = "⏭ 已跳过"
        st["recorded_str"] = "(跳过)"
        self._update_stage_row(self.cr_stage_idx, status=st["status"], recorded=st["recorded_str"])
        self._log(f"[⏭ 跳过] {st['name']}\n", "tx")
        if self.cr_autosave_var.get():
            self._autosave_crane_record(silent=True)
        if self.cr_stage_idx + 1 < len(self.cr_stages):
            self._select_crane_stage(self.cr_stage_idx + 1)

    def _update_stage_row(self, idx: int, status: str = None, recorded: str = None):
        iid = str(idx)
        if not self.cr_test_tree.exists(iid):
            return
        vals = list(self.cr_test_tree.item(iid, "values"))
        if status is not None:
            vals[4] = status
        if recorded is not None:
            vals[5] = recorded
        self.cr_test_tree.item(iid, values=vals)

    def _tick_crane_test(self):
        if not self.cr_test_running:
            return
        if self.ser is None or self.last_state == "FAULT":
            self._stop_crane_test(f"中止: 状态={self.last_state}", is_err=True, send_stop=False)
            return
        if self.cr_test_last_err:
            self._stop_crane_test(f"下位机返回错误: {self.cr_test_last_err}", is_err=True, send_stop=False)
            return

        now = time.monotonic()
        st = self.cr_stages[self.cr_stage_idx]
        cr_st = int(self.telem.get("cr", "0")) if self.telem else 0
        cur_v = self._get_current_axis_val(st["axis"])

        if self.cr_test_phase == "WAIT_MOTION":
            st_dt = now - self.cr_test_step_t0
            if cr_st in (1, 2):
                self.cr_test_saw_busy = True
            if cr_st == 3:
                self._stop_crane_test("下位机报塔吊 ERROR (可能已顶到机械限位！请检查并记录端点)", is_err=True, send_stop=True)
                return
            if st["axis"] == "claw":
                done = st_dt >= 0.22
            else:
                fallback_s = 0.25 if self.cr_test_last_delta <= 35.0 else 0.80
                done = (self.cr_test_saw_busy and cr_st == 0) or (
                    not self.cr_test_saw_busy and st_dt >= fallback_s and cr_st == 0
                )
            if done:
                pos_txt = f"{self._fmt_num(cur_v)}{st['unit']}" if cur_v is not None else "--"
                self._update_stage_row(self.cr_stage_idx, status="待确认", recorded=f"当前 {pos_txt}")
                if not self.cr_test_auto:
                    self._stop_crane_test(
                        f"步进完成 (当前 {st['axis'].upper()}={pos_txt}) | 可继续步进、改步长、回退或点「✅ 到端点」记录",
                        is_err=False, send_stop=False,
                    )
                    return
                # Auto mode: stop automatically once reference target is reached so it won't overshoot blindly
                ref_v = st["ref"]
                if st["key"] == "z_up" and "z_min" in self.cr_endpoints:
                    ref_v = self.cr_endpoints["z_min"]["value"] + 2.0
                elif st["key"] == "r_back" and "r_min" in self.cr_endpoints:
                    ref_v = self.cr_endpoints["r_min"]["value"] + 2.0
                reached_ref = cur_v is not None and (
                    (st["dir"] < 0 and cur_v <= ref_v + 0.2) or (st["dir"] > 0 and cur_v >= ref_v - 0.2)
                )
                if reached_ref:
                    self._stop_crane_test(
                        f"自动渐进已达参考值 ({pos_txt}) | 请确认机械间隙后点「✅ 到端点」记录，或改小步长继续微调",
                        is_err=False, send_stop=False,
                    )
                    return
                try:
                    dwell = max(0.15, min(5.0, float(self.cr_test_dwell_var.get().strip())))
                except ValueError:
                    dwell = 0.4
                self.cr_test_phase = "WAIT_DWELL"
                self.cr_test_dwell_end = now + dwell
            elif st_dt > 10.0:
                self._stop_crane_test("等待到位超时 (>10s)", is_err=True, send_stop=True)
                return

        elif self.cr_test_phase == "WAIT_DWELL":
            if now >= self.cr_test_dwell_end:
                self.cr_test_phase = "WAIT_MOTION"
                self.cr_test_step_t0 = now
                self.cr_test_saw_busy = False
                if not self._crane_wizard_send_one_step(+1):
                    return

        if self.cr_test_running:
            self.cr_test_after_id = self.after(50, self._tick_crane_test)

    def _get_effective_range(self, axis: str):
        """Prefer user-confirmed endpoints; fall back to observed 0x36 min/max."""
        lo_ep = self.cr_endpoints.get(f"{axis}_min", {}).get("value")
        hi_ep = self.cr_endpoints.get(f"{axis}_max", {}).get("value")
        lo_env, hi_env = self.cr_env[axis]
        lo = lo_ep if lo_ep is not None else lo_env
        hi = hi_ep if hi_ep is not None else hi_env
        if lo is not None and hi is not None and lo > hi:
            lo, hi = hi, lo
        is_confirmed = (lo_ep is not None) or (hi_ep is not None)
        return lo, hi, is_confirmed

    def _refresh_crane_range_display(self):
        if not hasattr(self, "cr_env_lbl"):
            return

        def fmt_rng(k, u, is_int=False):
            lo, hi, conf = self._get_effective_range(k)
            tag = "已确" if conf else "包络"
            if lo is None and hi is None:
                return f"{tag}   --  ~   --  {u:<2s} | 总行程   -- {u}"
            lo_s = f"{int(round(lo)):4d}" if (lo is not None and is_int) else (f"{lo:+6.1f}" if lo is not None else "  --  ")
            hi_s = f"{int(round(hi)):4d}" if (hi is not None and is_int) else (f"{hi:+6.1f}" if hi is not None else "  --  ")
            if lo is not None and hi is not None:
                sp = hi - lo
                sp_s = f"{int(round(sp)):4d}" if is_int else f"{sp:5.1f}"
            else:
                sp_s = "  -- "
            return f"{tag} {lo_s} ~ {hi_s} {u:<2s} | 总行程 {sp_s} {u}"

        self.cr_env_lbl.config(
            text=(
                f"5号 Yaw : {fmt_rng('yaw', '°')}\n"
                f"6号 伸缩R: {fmt_rng('r', 'mm')}\n"
                f"7号 升降Z: {fmt_rng('z', 'mm')}\n"
                f"U23 夹爪 : {fmt_rng('claw', 'us', is_int=True)}"
            )
        )
        if hasattr(self, "crane_tab2_env_lbl"):
            def short_span(k, u):
                lo, hi, _ = self._get_effective_range(k)
                if lo is None or hi is None:
                    return "--"
                return f"{lo:+.1f}~{hi:+.1f}(跨{hi - lo:.1f}{u})"
            self.crane_tab2_env_lbl.config(
                text=f"自动跨度: Y{short_span('yaw', '°')}\nR{short_span('r', 'mm')} Z{short_span('z', 'mm')}"
            )

    def _update_crane_test_telem(self, cy_s: str, cr_s: str, cz_s: str, cl_s: str, ce: int, cr_st: int):
        if not hasattr(self, "cr_env_lbl"):
            return
        for key, raw, bit in [("yaw", cy_s, 1), ("r", cr_s, 2), ("z", cz_s, 4)]:
            if ce & bit:
                try:
                    v = float(raw)
                    lo, hi = self.cr_env[key]
                    self.cr_env[key][0] = v if lo is None else min(lo, v)
                    self.cr_env[key][1] = v if hi is None else max(hi, v)
                except ValueError:
                    pass
        try:
            vcl = float(cl_s)
            if 500.0 <= vcl <= 2500.0:
                lo, hi = self.cr_env["claw"]
                self.cr_env["claw"][0] = vcl if lo is None else min(lo, vcl)
                self.cr_env["claw"][1] = vcl if hi is None else max(hi, vcl)
        except ValueError:
            pass
        self._refresh_crane_range_display()
        self._draw_crane_workspace_canvas()

    def _reset_crane_env(self):
        self.cr_env = {"yaw": [None, None], "r": [None, None], "z": [None, None], "claw": [None, None]}
        self._refresh_crane_range_display()
        self._log("[提示] 已清空 0x36 包络记录\n", "ok")

    def _mark_crane_point(self, custom_label: str = None):
        lbl = (custom_label or self.cr_mark_label_var.get()).strip() or f"标定点{len(self.cr_marked_points) + 1}"
        if not self.telem:
            messagebox.showinfo("提示", "尚未收到 0x36 遥测数据，请先连接串口并开启遥测。")
            return
        cy_s = self.telem.get("cy", "--")
        cr_s = self.telem.get("cr_r", "--")
        cz_s = self.telem.get("cz", "--")
        cl_s = self.telem.get("cl", str(self.claw_var.get()))
        rec = {
            "time": time.strftime("%H:%M:%S"),
            "label": lbl,
            "yaw": cy_s,
            "r": cr_s,
            "z": cz_s,
            "claw": cl_s,
        }
        self.cr_marked_points.append(rec)
        if hasattr(self, "cr_mark_tree"):
            iid = self.cr_mark_tree.insert("", tk.END, values=(lbl, cy_s, cr_s, cz_s, cl_s))
            self.cr_mark_tree.see(iid)
        self._log(f"[📌 补充记点] {lbl}: Yaw={cy_s}° | R={cr_s}mm | Z={cz_s}mm | 爪={cl_s}us\n", "ok")
        if self.cr_autosave_var.get():
            self._autosave_crane_record(silent=True)

    def _del_last_crane_mark(self):
        if not self.cr_marked_points:
            return
        removed = self.cr_marked_points.pop()
        children = self.cr_mark_tree.get_children()
        if children:
            self.cr_mark_tree.delete(children[-1])
        self._log(f"[删除记点] 已移除「{removed['label']}」\n", "tx")
        if self.cr_autosave_var.get():
            self._autosave_crane_record(silent=True)

    def _build_crane_record_payload(self) -> dict:
        confirmed_ranges = {}
        for axis in ("yaw", "r", "z", "claw"):
            lo_ep = self.cr_endpoints.get(f"{axis}_min", {}).get("value")
            hi_ep = self.cr_endpoints.get(f"{axis}_max", {}).get("value")
            span = round(hi_ep - lo_ep, 2) if (lo_ep is not None and hi_ep is not None) else None
            confirmed_ranges[axis] = {"min": lo_ep, "max": hi_ep, "span": span}
        return {
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "zero_definition": "Yaw=0°(发车对角), R=0mm(蓝轮对前第2凹陷/2.5齿), Z=0mm(指底抵托盘口)",
            "confirmed_ranges": confirmed_ranges,
            "confirmed_endpoints": self.cr_endpoints,
            "stage_positions": self.cr_prev_stage_vals,
            "envelope_0x36": {
                k: {
                    "min": round(v[0], 2) if v[0] is not None else None,
                    "max": round(v[1], 2) if v[1] is not None else None,
                    "span": round(v[1] - v[0], 2) if (v[0] is not None and v[1] is not None) else None,
                }
                for k, v in self.cr_env.items()
            },
            "stages": [
                {
                    "index": i + 1,
                    "key": s["key"],
                    "name": s["name"],
                    "status": s.get("status", "待测量"),
                    "recorded": s.get("recorded_str", "--"),
                }
                for i, s in enumerate(self.cr_stages)
            ],
            "extra_marked_points": self.cr_marked_points,
        }

    def _format_crane_record_text(self) -> str:
        p = self._build_crane_record_payload()
        lines = [
            f"=== R11 塔吊实际活动范围测量记录 ({p['timestamp']}) ===",
            f"零点定义: {p['zero_definition']}",
            "",
            "[1] 已确认的活动范围端点 (推荐以此为准):",
        ]
        for key, name, unit in [
            ("yaw", "5号 Yaw 旋转", "°"),
            ("r", "6号 R   伸缩", "mm"),
            ("z", "7号 Z   升降", "mm"),
            ("claw", "U23 夹爪脉宽", "us"),
        ]:
            rg = p["confirmed_ranges"][key]
            lo, hi, sp = rg["min"], rg["max"], rg["span"]
            lines.append(
                f"  {name}: min={lo if lo is not None else '--'} {unit}, "
                f"max={hi if hi is not None else '--'} {unit}, "
                f"总行程={sp if sp is not None else '--'} {unit}"
            )

        lines.append("")
        lines.append("[2] 全程 0x36 自动包络极值:")
        for key, name, unit in [
            ("yaw", "5号 Yaw 旋转", "°"),
            ("r", "6号 R   伸缩", "mm"),
            ("z", "7号 Z   升降", "mm"),
            ("claw", "U23 夹爪脉宽", "us"),
        ]:
            ev = p["envelope_0x36"][key]
            if ev["min"] is None:
                lines.append(f"  {name}: 暂无数据")
            else:
                lines.append(f"  {name}: {ev['min']:+.2f} ~ {ev['max']:+.2f} {unit} (总跨度 {ev['span']:.2f} {unit})")

        lines.append("")
        lines.append("[3] 12 项向导明细:")
        for s in p["stages"]:
            lines.append(f"  {s['index']:02d}. [{s['status']}] {s['name']} -> {s['recorded']}")

        if self.cr_marked_points:
            lines.append("")
            lines.append(f"[4] 额外补充标定点 ({len(self.cr_marked_points)} 条):")
            for i, m in enumerate(self.cr_marked_points, 1):
                lines.append(
                    f"  {i:02d}. [{m['time']}] {m['label']:<12s} | Yaw={m['yaw']}°  R={m['r']}mm  Z={m['z']}mm  爪={m['claw']}us"
                )
        return "\n".join(lines) + "\n"

    def _autosave_crane_record(self, silent: bool = True):
        try:
            with open(self.cr_record_json_path, "w", encoding="utf-8") as f:
                json.dump(self._build_crane_record_payload(), f, ensure_ascii=False, indent=2)
            with open(self.cr_record_path, "w", encoding="utf-8") as f:
                f.write(self._format_crane_record_text())
            if not silent:
                self._log(
                    f"[自动保存完成] 已写入:\n  {self.cr_record_json_path}\n  {self.cr_record_path}\n",
                    "ok",
                )
        except Exception as exc:
            self._log(f"[保存失败] {exc}\n", "err")

    def _export_crane_record(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".json",
            initialdir=os.path.dirname(self.cr_record_json_path),
            initialfile=f"crane_range_{time.strftime('%Y%m%d_%H%M%S')}.json",
            filetypes=[("JSON Data", "*.json"), ("Text Report", "*.txt"), ("All", "*.*")],
        )
        if not path:
            return
        try:
            if path.lower().endswith(".json"):
                with open(path, "w", encoding="utf-8") as f:
                    json.dump(self._build_crane_record_payload(), f, ensure_ascii=False, indent=2)
            else:
                with open(path, "w", encoding="utf-8") as f:
                    f.write(self._format_crane_record_text())
            self._log(f"--- 已另存塔吊活动范围测试记录: {path} ---\n", "ok")
            messagebox.showinfo("导出成功", f"测试记录已保存到:\n{path}")
        except Exception as exc:
            messagebox.showerror("导出失败", str(exc))

    def _apply_env_to_limits(self):
        applied = []
        for key, vmin, vmax, unit in [
            ("yaw", self.lim_yaw_min, self.lim_yaw_max, "°"),
            ("r", self.lim_r_min, self.lim_r_max, "mm"),
            ("z", self.lim_z_min, self.lim_z_max, "mm"),
            ("claw", self.lim_claw_min, self.lim_claw_max, "us"),
        ]:
            lo, hi, _ = self._get_effective_range(key)
            if lo is not None and hi is not None and hi - lo >= 2.0:
                vmin.set(self._fmt_num(lo))
                vmax.set(self._fmt_num(hi))
                applied.append(f"{key.upper()}[{self._fmt_num(lo)}~{self._fmt_num(hi)}{unit}]")
        if not applied:
            messagebox.showinfo("提示", "尚未记录到有效的活动范围端点，请先测量。")
            return
        self._log(f"[同步] 已将实测范围写入 Tab2 软限位: {', '.join(applied)}\n", "ok")

    def _draw_crane_workspace_canvas(self):
        if not hasattr(self, "cr_test_canvas"):
            return
        c = self.cr_test_canvas
        c.delete("all")
        cx, cy = 152.0, 99.0
        scale = 80.0 / 315.0
        r_inner = 165.3 * scale
        r_outer = 305.6 * scale

        c.create_oval(cx - r_outer, cy - r_outer, cx + r_outer, cy + r_outer, outline="#3498db", width=2)
        c.create_oval(cx - r_inner, cy - r_inner, cx + r_inner, cy + r_inner, outline="#455a64", dash=(3, 3))
        c.create_line(cx - r_outer - 5, cy, cx + r_outer + 5, cy, fill="#2c3e50")
        c.create_line(cx, cy - r_outer - 5, cx, cy + r_outer + 5, fill="#2c3e50")
        c.create_text(cx, 9, text="工作侧 (-180°/环&转盘)", fill="#7f8c8d", font=("Microsoft YaHei UI", 7))
        c.create_text(cx, 187, text="托盘侧 (0°发车对角)", fill="#7f8c8d", font=("Microsoft YaHei UI", 7))

        def pol_pt(yaw_deg: float, r_mm: float):
            ang = math.radians(90.0 - yaw_deg)
            rad = (165.3 + max(0.0, min(142.0, r_mm)) * (140.3 / 142.0)) * scale
            return cx + rad * math.cos(ang), cy + rad * math.sin(ang)

        for lbl, y_d, r_m, col in [
            ("T1", 51.2, 6.5, "#f1c40f"),
            ("T2", 19.3, 6.8, "#f1c40f"),
            ("T3", -12.8, 7.0, "#f1c40f"),
            ("环1", -123.0, 128.0, "#1abc9c"),
            ("环2", -157.0, 72.0, "#1abc9c"),
            ("环3", -191.0, 104.0, "#1abc9c"),
            ("S1", -198.0, 55.0, "#9b59b6"),
            ("S3", -158.0, 121.0, "#9b59b6"),
        ]:
            px, py = pol_pt(y_d, r_m)
            c.create_oval(px - 5, py - 5, px + 5, py + 5, outline=col, width=1.5)
            c.create_text(px, py - 9, text=lbl, fill=col, font=("Consolas", 7))

        try:
            live_y = float(self.telem.get("cy", "0")) if self.telem else 0.0
            live_r = float(self.telem.get("cr_r", "0")) if self.telem else 0.0
            live_z = float(self.telem.get("cz", "0")) if self.telem else 0.0
        except ValueError:
            live_y, live_r, live_z = 0.0, 0.0, 0.0
        ax, ay = pol_pt(live_y, live_r)
        c.create_line(cx, cy, ax, ay, fill="#f39c12", width=3)
        c.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="#ecf0f1", outline="")
        c.create_oval(ax - 5, ay - 5, ax + 5, ay + 5, fill="#e74c3c", outline="white", width=1.5)

        bx0, bx1 = 318, 344
        by0, by1 = 20, 178
        c.create_text((bx0 + bx1) / 2, 10, text="Z高度(mm)", fill="#ecf0f1", font=("Microsoft YaHei UI", 7, "bold"))
        c.create_rectangle(bx0, by0, bx1, by1, fill="#222834", outline="#546e7a")

        def z_to_y(z_mm: float) -> float:
            u = (max(-64.0, min(95.0, z_mm)) - (-64.0)) / 159.0
            return by0 + u * (by1 - by0)

        y_warn = z_to_y(-15.0)
        c.create_rectangle(bx0 + 1, y_warn, bx1 - 1, by1 - 1, fill="#4a1e1e", outline="")
        for z_ref, txt, col in [(-64, "-64顶", "#2ecc71"), (-60, "-60安", "#1abc9c"), (-15, "-15禁转", "#e74c3c"), (0, "0托盘", "#f1c40f"), (38, "+38盘", "#e67e22"), (52, "+52颈", "#3498db"), (95, "+95底", "#95a5a6")]:
            yr = z_to_y(z_ref)
            c.create_line(bx0 - 3, yr, bx1 + 2, yr, fill=col)
            c.create_text(bx1 + 4, yr, text=txt, fill=col, anchor=tk.W, font=("Consolas", 7))

        yz = z_to_y(live_z)
        c.create_rectangle(bx0 + 3, yz - 3, bx1 - 3, yz + 3, fill="#f39c12", outline="white")

    # -------------------------------------------------------------------------
    # Tab 8: Full-Car Visual Closed-Loop Sim-to-Real Orchestrator
    # -------------------------------------------------------------------------
    def _build_tab_full_sim2real(self):
        tab = ttk.Frame(self.nb, padding=8)
        self.nb.add(tab, text="8. 整车视觉闭环联调")

        ctrl = ttk.LabelFrame(
            tab,
            text="Sim-to-Real 整车视觉闭环一键联调 (底盘 + 塔吊 R=88mm前绕 + Jetson Wi-Fi 视觉对中/转盘/码垛)",
            padding=7,
        )
        ctrl.pack(fill=tk.X, pady=(0, 6))

        # Row 1: Mode, Start Zone, Task Code
        r1 = ttk.Frame(ctrl)
        r1.pack(fill=tk.X, pady=2)
        ttk.Label(r1, text="运行范围:").pack(side=tk.LEFT)
        self.fc_mode_var = tk.StringVar(value="完整两批全程 (Batch 1+2)")
        ttk.Combobox(
            r1,
            textvariable=self.fc_mode_var,
            values=[
                "完整两批全程 (Batch 1+2)",
                "仅第1批全程 (Batch 1)",
                "原地单测: 原料区视觉抓3颗",
                "原地单测: 粗加工区视觉放+回取",
                "原地单测: 暂存区底层放料",
                "原地单测: 暂存区视觉码垛",
            ],
            state="readonly",
            width=26,
        ).pack(side=tk.LEFT, padx=(3, 10))

        ttk.Label(r1, text="出发区:").pack(side=tk.LEFT)
        self.fc_start_var = tk.StringVar(value="启停区1(左下)")
        ttk.Combobox(
            r1,
            textvariable=self.fc_start_var,
            values=["启停区1(左下)", "启停区2(左上)"],
            state="readonly",
            width=13,
        ).pack(side=tk.LEFT, padx=(3, 10))

        ttk.Label(r1, text="任务码:").pack(side=tk.LEFT)
        ttk.Entry(r1, textvariable=self.task_var, width=18, font=("Consolas", 10)).pack(side=tk.LEFT, padx=(3, 8))

        self.fc_vis_en_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(r1, text="启用视觉闭环(IBVS+靶环)", variable=self.fc_vis_en_var).pack(side=tk.LEFT, padx=4)
        self.fc_cam_flip_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(r1, text="相机180°镜像", variable=self.fc_cam_flip_var).pack(side=tk.LEFT, padx=4)
        self.fc_step_pause_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(r1, text="每阶段暂停确认", variable=self.fc_step_pause_var).pack(side=tk.LEFT, padx=4)

        # Row 2: Key Real-Car Tunable Parameters (editable right before run!)
        r2 = ttk.Frame(ctrl)
        r2.pack(fill=tk.X, pady=(4, 2))
        ttk.Label(r2, text="速度倍率:").pack(side=tk.LEFT, padx=(2, 1))
        self.fc_scale_var = tk.StringVar(value="0.33x (1/3慢速)")
        scale_cb = ttk.Combobox(
            r2,
            textvariable=self.fc_scale_var,
            values=["0.33x (1/3慢速)", "0.50x (半速)", "1.00x (全速)"],
            state="readonly",
            width=14,
        )
        scale_cb.pack(side=tk.LEFT, padx=(0, 6))
        scale_cb.bind("<<ComboboxSelected>>", lambda _e: self._fc_on_scale_change())

        self.fc_spd_var = tk.StringVar(value="75")
        self.fc_claw_close_var = tk.StringVar(value="1480")
        self.fc_z_safe_var = tk.StringVar(value="-60")
        self.fc_z_tray_var = tk.StringVar(value="-35.6")
        self.fc_z_gnd_var = tk.StringVar(value="52.2")
        self.fc_z_turn_var = tk.StringVar(value="-37.8")
        for lbl_t, sv, w in [
            ("底盘速:", self.fc_spd_var, 4),
            ("夹紧(us):", self.fc_claw_close_var, 5),
            ("Z安全:", self.fc_z_safe_var, 5),
            ("Z托盘:", self.fc_z_tray_var, 5),
            ("Z地面:", self.fc_z_gnd_var, 5),
            ("Z转盘:", self.fc_z_turn_var, 5),
        ]:
            ttk.Label(r2, text=lbl_t).pack(side=tk.LEFT, padx=(3, 1))
            ttk.Entry(r2, textvariable=sv, width=w, justify=tk.CENTER).pack(side=tk.LEFT, padx=(0, 3))

        self.fc_auto_zero_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(r2, text="启动自动ZERO", variable=self.fc_auto_zero_var).pack(side=tk.LEFT, padx=(4, 2))
        ttk.Button(r2, text="刷新预览", command=self._fc_rebuild_preview).pack(side=tk.RIGHT, padx=2)

        # Row 2B: Live Yaw Ratio / Backlash & Fixed 3-Tray Yaw/R Fine-Tuning + Quick Verify
        r2b = ttk.Frame(ctrl)
        r2b.pack(fill=tk.X, pady=(2, 2))
        self.fc_yaw_ratio_var = tk.StringVar(value="3.00")
        self.fc_yaw_bl_var = tk.StringVar(value="0.0")
        self.fc_t1_yaw_var = tk.StringVar(value="51.9")
        self.fc_t2_yaw_var = tk.StringVar(value="19.6")
        self.fc_t3_yaw_var = tk.StringVar(value="-11.5")
        self.fc_tray_r_var = tk.StringVar(value="3.0,2.5,4.0")
        for lbl_t, sv, w in [
            ("Yaw传动比:", self.fc_yaw_ratio_var, 5),
            ("Yaw背隙(°):", self.fc_yaw_bl_var, 5),
            ("T1 Yaw:", self.fc_t1_yaw_var, 5),
            ("T2 Yaw:", self.fc_t2_yaw_var, 5),
            ("T3 Yaw:", self.fc_t3_yaw_var, 6),
            ("托盘R(1/2/3):", self.fc_tray_r_var, 10),
        ]:
            ttk.Label(r2b, text=lbl_t).pack(side=tk.LEFT, padx=(3, 1))
            ttk.Entry(r2b, textvariable=sv, width=w, justify=tk.CENTER).pack(side=tk.LEFT, padx=(0, 3))
        ttk.Button(r2b, text="下发Yaw参数", command=self._fc_apply_yaw_params).pack(side=tk.LEFT, padx=(4, 2))
        for slot_i in (1, 2, 3):
            ttk.Button(r2b, text=f"测T{slot_i}", width=4, command=lambda s=slot_i: self._fc_quick_test_tray(s)).pack(side=tk.LEFT, padx=1)
        tk.Button(
            r2b, text="🎯 视觉校准Yaw(白托盘T2)", bg="#16a085", fg="white",
            font=("Microsoft YaHei UI", 8, "bold"), padx=6, pady=1,
            command=self._fc_visual_cal_yaw_tray2,
        ).pack(side=tk.LEFT, padx=(6, 2))
        self.fc_yaw_off_var = tk.StringVar(value="0.00")
        ttk.Label(r2b, text="零偏(°):").pack(side=tk.LEFT, padx=(4, 1))
        ttk.Entry(r2b, textvariable=self.fc_yaw_off_var, width=6, justify=tk.CENTER).pack(side=tk.LEFT, padx=(0, 2))

        # Row 2C: Tray Placement Fine-Tuning (anti-crush drop lift + long-return trim) & Turntable Distance Robustness
        r2c = ttk.Frame(ctrl)
        r2c.pack(fill=tk.X, pady=(1, 2))
        self.fc_tray_place_yaw_var = tk.StringVar(value="0.0")
        self.fc_tray_drop_lift_var = tk.StringVar(value="4.0")
        self.fc_tt_watch_r_var = tk.StringVar(value="25.0")
        for lbl_t, sv, w in [
            ("放盘Yaw偏(°):", self.fc_tray_place_yaw_var, 5),
            ("放盘抬高(mm):", self.fc_tray_drop_lift_var, 5),
            ("转盘监视R(mm):", self.fc_tt_watch_r_var, 5),
        ]:
            ttk.Label(r2c, text=lbl_t).pack(side=tk.LEFT, padx=(3, 1))
            ttk.Entry(r2c, textvariable=sv, width=w, justify=tk.CENTER).pack(side=tk.LEFT, padx=(0, 4))
        self.fc_test_from_work_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(r2c, text="测盘模拟工作侧回盘(-155°→盘)", variable=self.fc_test_from_work_var).pack(side=tk.LEFT, padx=4)
        self.fc_test_tray_drop_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(r2c, text="测盘下探至放高", variable=self.fc_test_tray_drop_var).pack(side=tk.LEFT, padx=4)
        self.fc_tt_auto_nudge_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(r2c, text="转盘距离自动微调底盘", variable=self.fc_tt_auto_nudge_var).pack(side=tk.LEFT, padx=4)
        self.fc_tray_preset_b = False
        self.fc_tray_preset_btn = tk.Button(
            r2c, text="🔄 档位A (全工位+0°)", bg="#34495e", fg="white",
            font=("Microsoft YaHei UI", 8, "bold"), padx=6, pady=1,
            command=self._fc_toggle_tray_preset_136,
        )
        self.fc_tray_preset_btn.pack(side=tk.LEFT, padx=(6, 2))

        # Row 3: Action buttons + live vision status badge
        r3 = ttk.Frame(ctrl)
        r3.pack(fill=tk.X, pady=(4, 1))
        self.fc_start_btn = tk.Button(
            r3, text="▶ 一键启动整车联调", bg="#27ae60", fg="white",
            font=("Microsoft YaHei UI", 10, "bold"), padx=12, pady=3,
            command=self._start_full_sim2real,
        )
        self.fc_start_btn.pack(side=tk.LEFT, padx=2)

        self.fc_pause_btn = tk.Button(
            r3, text="⏸ 暂停", bg="#2980b9", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=3,
            command=self._toggle_pause_full_sim2real, state=tk.DISABLED,
        )
        self.fc_pause_btn.pack(side=tk.LEFT, padx=3)

        self.fc_next_btn = tk.Button(
            r3, text="⏭ 继续下一阶段", bg="#8e44ad", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=3,
            command=self._fc_step_continue, state=tk.DISABLED,
        )
        self.fc_next_btn.pack(side=tk.LEFT, padx=3)

        self.fc_stop_btn = tk.Button(
            r3, text="⏹ 停止", bg="#e67e22", fg="white",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=3,
            command=lambda: self._stop_full_sim2real("已手动停止", send_stop=True), state=tk.DISABLED,
        )
        self.fc_stop_btn.pack(side=tk.LEFT, padx=3)

        ttk.Button(r3, text="🏠 安全回零(0,0,0)", command=self._safe_return_crane_zero).pack(side=tk.LEFT, padx=(6, 2))
        ttk.Button(r3, text="🔓 解除堵转 (0x0E)", command=lambda: self.send_cmd("CRANE UNSTALL")).pack(side=tk.LEFT, padx=3)

        self.fc_status_lbl = ttk.Label(
            r3,
            text="就绪 | 请确认: ①串口已连 ②Tab5 Jetson图传已连 ③塔吊已摆发车零点",
            font=("Microsoft YaHei UI", 9, "bold"),
            foreground="#1a5276",
        )
        self.fc_status_lbl.pack(side=tk.RIGHT, padx=4)

        # Body: left stage checklist table, right live diagnostic console
        body = ttk.Frame(tab)
        body.pack(fill=tk.BOTH, expand=True)

        left = ttk.LabelFrame(body, text="整车视觉闭环阶段进度 (点击暂停/急停随时介入)", padding=5)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        fcols = ("idx", "stage", "detail", "status", "dt")
        self.fc_tree = ttk.Treeview(left, columns=fcols, show="headings", height=16)
        for c, title, w in [
            ("idx", "#", 30),
            ("stage", "阶段名称", 165),
            ("detail", "执行内容与视觉策略", 295),
            ("status", "状态", 85),
            ("dt", "耗时", 62),
        ]:
            self.fc_tree.heading(c, text=title)
            self.fc_tree.column(c, width=w, anchor=tk.W if c in ("stage", "detail") else tk.CENTER)
        fvsb = ttk.Scrollbar(left, orient=tk.VERTICAL, command=self.fc_tree.yview)
        self.fc_tree.configure(yscrollcommand=fvsb.set)
        self.fc_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        fvsb.pack(side=tk.RIGHT, fill=tk.Y)

        right = ttk.LabelFrame(body, text="联调诊断日志 (视觉坐标 / 塔吊逆解 / 故障定位)", padding=5)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=False)
        self.fc_log_text = tk.Text(right, width=48, height=18, font=("Consolas", 8), state=tk.DISABLED)
        self.fc_log_text.pack(fill=tk.BOTH, expand=True)
        self.fc_log_text.tag_configure("ok", foreground="#27ae60")
        self.fc_log_text.tag_configure("err", foreground="#c0392b")
        self.fc_log_text.tag_configure("info", foreground="#2980b9")

        self.fc_mode_var.trace_add("write", lambda *_: self._fc_rebuild_preview())
        self.fc_start_var.trace_add("write", lambda *_: self._fc_rebuild_preview())
        self._fc_rebuild_preview()

    # ---------------- R11 Analytical Kinematics & Vision Projection ----------------
    @staticmethod
    def _r11_fk_body(yaw_deg: float, r_mm: float):
        """Forward kinematics: (crane_yaw_deg, crane_r_mm) -> grip_center body (bx_mm, by_mm)."""
        yaw_ax_x, yaw_ax_y = 22.0, -61.305
        s0, q0 = 164.8, 48.6  # synced to real 2.5-tooth R=0 home (tray_r=0.0 mm)
        arm_rad = math.radians(52.374 + yaw_deg)
        s = s0 + r_mm
        bx = yaw_ax_x + s * math.cos(arm_rad) - q0 * math.sin(arm_rad)
        by = yaw_ax_y + s * math.sin(arm_rad) + q0 * math.cos(arm_rad)
        return bx, by

    @staticmethod
    def _r11_ik_body(bx_mm: float, by_mm: float, branch: str = "front", closed_jaw: bool = False):
        """Analytical R11 IK: body (bx_mm, by_mm) -> (yaw_deg in [-280,115], r_mm in [0,142])."""
        yaw_ax_x, yaw_ax_y = 22.0, -61.305
        s0 = 164.8 + (0.90 if closed_jaw else 0.0)  # synced to real 2.5-tooth R=0 home (tray_r=0.0 mm)
        q0 = 48.6
        dx = bx_mm - yaw_ax_x
        dy = by_mm - yaw_ax_y
        L = math.hypot(dx, dy)
        if L <= q0 + 1.0:
            raise ValueError(f"塔吊逆解不可达: L={L:.1f}mm <= q0={q0:.1f}mm")
        s_t = math.sqrt(L * L - q0 * q0)
        r_mm = s_t - s0
        arm_deg = math.degrees(math.atan2(dy, dx) - math.atan2(q0, s_t))
        yaw_deg = ((arm_deg - 52.374 + 180.0) % 360.0) - 180.0
        if branch == "front" and yaw_deg > 100.0:
            yaw_deg -= 360.0
        if not (-280.5 <= yaw_deg <= 115.5):
            raise ValueError(f"塔吊 Yaw 超限: {yaw_deg:.1f}° 不在 [-280, +115]")
        if not (-2.0 <= r_mm <= 142.5):
            raise ValueError(f"塔吊 R 超限: {r_mm:.1f}mm 不在 [0, 142]")
        return max(-280.0, min(115.0, yaw_deg)), max(0.0, min(142.0, r_mm))

    def _fc_pixel_to_body_xy(self, u: float, v: float, depth_mm: float, cur_yaw_deg: float, cur_r_mm: float):
        """Project 320x240 MaixCAM pixel (u, v) to body-frame (bx_mm, by_mm), compensating printed camera offset."""
        u_ref, v_ref = self._cam_offset_target_px(depth_mm)
        f_px = 120.0 / math.tan(math.radians(29.0))
        sgn = -1.0 if self.fc_cam_flip_var.get() else 1.0
        # +u = right in camera (-q_dir), -v = up in camera (+r_dir)
        du = (u - u_ref) * sgn
        dv = (v - v_ref) * sgn
        dr_mm = -(dv / f_px) * depth_mm
        dq_mm = -(du / f_px) * depth_mm
        cur_bx, cur_by = self._r11_fk_body(cur_yaw_deg, cur_r_mm)
        arm_rad = math.radians(52.374 + cur_yaw_deg)
        dx_b = dr_mm * math.cos(arm_rad) - dq_mm * math.sin(arm_rad)
        dy_b = dr_mm * math.sin(arm_rad) + dq_mm * math.cos(arm_rad)
        return cur_bx + dx_b, cur_by + dy_b, math.hypot(du, dv)

    def _fc_parse_task(self):
        code = self.task_var.get().strip()
        if not re.fullmatch(r"[123]{3}\+[123]{3}\+[123]{3}\+[123]{3}", code):
            raise ValueError(f"任务码格式错误: {code} (应为如 132+231+213+132)")
        g1, g2, g3, g4 = code.split("+")
        b1_cols = [int(c) for c in g1]
        b1_rings = [int(c) for c in g2]
        b2_cols = [int(c) for c in g3]
        b2_rough_rings = [int(c) for c in g4]
        ring_by_col = {b1_cols[i]: b1_rings[i] for i in range(3)}
        b2_stor_rings = [ring_by_col[c] for c in b2_cols]
        return {
            "code": code,
            "b1": [{"color_id": b1_cols[i], "rough": b1_rings[i], "storage": b1_rings[i]} for i in range(3)],
            "b2": [{"color_id": b2_cols[i], "rough": b2_rough_rings[i], "storage": b2_stor_rings[i]} for i in range(3)],
        }

    def _fc_build_plan(self):
        mode = self.fc_mode_var.get()
        sz = 2 if "2" in self.fc_start_var.get() else 1
        plan = []
        if mode.startswith("原地单测: 原料区"):
            plan.append(("tt_b1", "原料区视觉抓3颗", "R=0轨外监视S1→张爪径向直入→IBVS抓放托盘1/2/3"))
        elif mode.startswith("原地单测: 粗加工区"):
            plan.append(("rough_b1", "粗加工区放料+回取", "3黑环视觉拟合→托盘1/2前绕R=88→正序放→正序回取"))
        elif mode.startswith("原地单测: 暂存区底层"):
            plan.append(("stor_b1", "暂存区底层放料", "3黑环视觉拟合→托盘1/2前绕R=88→正序放底层"))
        elif mode.startswith("原地单测: 暂存区视觉码垛"):
            plan.append(("stor_b2", "暂存区视觉码垛", "逐环HSV扫底层顶面→托盘1/2前绕R=88→叠放+70mm"))
        else:
            plan.append(("drive_tt1", f"启停区{sz} → 原料区", "手动任务码免扫码→中央通道直奔原料区 (TURN +90°)"))
            plan.append(("tt_b1", "第1批 原料区抓3颗", "R=0轨外监视S1→按任务码正序抓放托盘1/2/3"))
            plan.append(("drive_r1", "原料区 → 粗加工区", "纵道直行穿中心→粗加工区对准 (TURN -90°)"))
            plan.append(("rough_b1", "第1批 粗加工放+回取", "3黑环视觉拟合→R=88前绕正序放料→正序回取"))
            plan.append(("drive_s1", "粗加工区 → 暂存区", "经十字中心→右侧暂存区对准 (TURN 180°)"))
            plan.append(("stor_b1", "第1批 暂存底层放料", "3黑环视觉拟合→R=88前绕正序放底层"))
            if "1+2" in mode:
                plan.append(("drive_tt2", "暂存区 → 原料区(第2批)", "经十字中心→下方原料区 (TURN +90°)"))
                plan.append(("tt_b2", "第2批 原料区抓3颗", "R=0轨外监视S1→按第2批任务码正序抓放托盘1/2/3"))
                plan.append(("drive_r2", "原料区 → 粗加工区(第2批)", "纵道直行穿中心→粗加工区 (TURN -90°)"))
                plan.append(("rough_b2", "第2批 粗加工放+回取", "3黑环视觉拟合→R=88前绕正序放料→正序回取"))
                plan.append(("drive_s2", "粗加工区 → 暂存区(码垛)", "经十字中心→右侧暂存区 (TURN 180°)"))
                plan.append(("stor_b2", "第2批 暂存视觉码垛", "逐环HSV扫底层顶面→R=88前绕叠放+70mm"))
            plan.append(("drive_home", f"返回启停区{sz}", "横道贯通→左侧灰道→稳停出发区"))
        return plan

    def _fc_rebuild_preview(self):
        if self.fc_running:
            return
        self.fc_steps = self._fc_build_plan()
        self.fc_tree.delete(*self.fc_tree.get_children())
        for i, (key, name, detail) in enumerate(self.fc_steps):
            self.fc_tree.insert("", tk.END, iid=str(i), values=(i + 1, name, detail, "待执行", "--"))

    def _fc_ui_log(self, msg: str, tag: str = None):
        def _do():
            ts = time.strftime("%H:%M:%S")
            self.fc_log_text.config(state=tk.NORMAL)
            self.fc_log_text.insert(tk.END, f"[{ts}] {msg}\n", tag)
            self.fc_log_text.see(tk.END)
            self.fc_log_text.config(state=tk.DISABLED)
            self._log(f"[整车联调] {msg}\n", "err" if tag == "err" else ("ok" if tag == "ok" else None))
        self.after(0, _do)

    def _fc_ui_row(self, idx: int, status: str = None, dt: str = None):
        def _do():
            iid = str(idx)
            if not self.fc_tree.exists(iid):
                return
            vals = list(self.fc_tree.item(iid, "values"))
            if status is not None:
                vals[3] = status
            if dt is not None:
                vals[4] = dt
            self.fc_tree.item(iid, values=vals)
            self.fc_tree.see(iid)
        self.after(0, _do)

    def _fc_ui_status(self, txt: str, fg: str = "#1a5276"):
        self.after(0, lambda: self.fc_status_lbl.config(text=txt, foreground=fg))

    def _start_full_sim2real(self):
        if self.fc_running:
            return
        if self.ser is None:
            messagebox.showwarning("未连接串口", "请先在顶部连接 STM32 串口 (COM3)。")
            return
        if self.fc_vis_en_var.get() and self.wifi_sock is None:
            if not messagebox.askyesno(
                "Jetson 图传未连接",
                "Tab 5 的 Jetson Wi-Fi 图传尚未连接！\n是否自动尝试连接 192.168.137.100:9200 并继续？\n（点「否」可先去 Tab 5 手动连接，或取消勾选「启用视觉闭环」）",
            ):
                return
            self._connect_wifi()
        try:
            task = self._fc_parse_task()
        except ValueError as exc:
            messagebox.showerror("任务码错误", str(exc))
            return

        if not self.telem_var.get():
            self.telem_var.set(True)
            self._toggle_telem()

        self._fc_rebuild_preview()
        self.fc_running = True
        self.fc_stop_evt.clear()
        self.fc_pause_evt.clear()
        self.fc_step_evt.clear()
        self.fc_last_err = ""
        self.fc_start_btn.config(state=tk.DISABLED)
        self.fc_pause_btn.config(state=tk.NORMAL, text="⏸ 暂停")
        self.fc_next_btn.config(state=tk.DISABLED)
        self.fc_stop_btn.config(state=tk.NORMAL)

        self.fc_log_text.config(state=tk.NORMAL)
        self.fc_log_text.delete("1.0", tk.END)
        self.fc_log_text.config(state=tk.DISABLED)

        cfg = self._fc_read_cfg()
        self.fc_thread = threading.Thread(target=self._fc_worker, args=(task, cfg), daemon=True)
        self.fc_thread.start()

    def _fc_get_speed_scale(self) -> float:
        txt = self.fc_scale_var.get()
        if "0.33" in txt:
            return 1.0 / 3.0
        if "0.50" in txt:
            return 0.5
        return 1.0

    def _fc_on_scale_change(self):
        sc = self._fc_get_speed_scale()
        self.fc_spd_var.set(str(max(40, int(round(220.0 * sc / 5.0) * 5))))

    def _fc_read_cfg(self) -> dict:
        def _gf(var, default):
            try:
                return float(var.get().strip())
            except ValueError:
                return default
        sc = self._fc_get_speed_scale()
        def _parse_tray_rs(text: str):
            parts = [p.strip() for p in text.replace("，", ",").replace("/", ",").split(",") if p.strip()]
            vals = []
            for p in parts[:3]:
                try:
                    vals.append(max(0.0, min(142.0, float(p))))
                except ValueError:
                    pass
            if len(vals) == 3:
                return {1: vals[0], 2: vals[1], 3: vals[2]}
            if len(vals) == 1:
                return {1: vals[0], 2: vals[0], 3: vals[0]}
            return {1: 3.0, 2: 2.5, 3: 4.0}
        tray_rs = _parse_tray_rs(self.fc_tray_r_var.get())
        return {
            "start_zone": 2 if "2" in self.fc_start_var.get() else 1,
            "speed_scale": sc,
            "spd": int(max(30, min(280, _gf(self.fc_spd_var, round(220.0 * sc))))),
            "nudge_spd": int(max(45, round(130.0 * sc))),
            "crane_yaw_rpm": int(max(30, round(180.0 * sc))),
            "crane_r_rpm": int(max(45, round(340.0 * sc))),
            "crane_z_rpm": int(max(50, round(420.0 * sc))),
            "crane_acc": int(max(35, round(180.0 * sc))),
            "imu_max_wz": int(max(65, round(160.0 * sc))),
            "chassis_timeout_s": max(25.0, 26.0 / sc),
            "crane_timeout_s": max(8.0, 8.0 / sc),
            "claw_close": int(max(1479, min(2100, _gf(self.fc_claw_close_var, 1480.0)))),
            "claw_open_tray": 1690,
            "claw_open_gnd": 1800,
            "claw_open_turn": 1940,
            "claw_open_wide": 2080,
            "z_safe": max(-64.0, min(-20.0, _gf(self.fc_z_safe_var, -60.0))),
            "z_tray": max(-64.0, min(38.0, _gf(self.fc_z_tray_var, -35.6))),
            "tray_place_yaw": max(-10.0, min(10.0, _gf(self.fc_tray_place_yaw_var, 0.0))),
            "tray_drop_lift": max(0.0, min(15.0, _gf(self.fc_tray_drop_lift_var, 4.0))),
            "tt_watch_r": max(0.0, min(70.0, _gf(self.fc_tt_watch_r_var, 25.0))),
            "tt_auto_nudge": bool(self.fc_tt_auto_nudge_var.get()),
            "z_gnd": max(-64.0, min(95.0, _gf(self.fc_z_gnd_var, 52.2))),
            "z_turn": max(-64.0, min(38.0, _gf(self.fc_z_turn_var, -37.8))),
            "yaw_ratio": max(0.5, min(20.0, _gf(self.fc_yaw_ratio_var, 3.0))),
            "yaw_backlash": max(-15.0, min(15.0, _gf(self.fc_yaw_bl_var, 0.0))),
            "tray_yaws": {
                1: max(-280.0, min(115.0, _gf(self.fc_t1_yaw_var, 51.9))),
                2: max(-280.0, min(115.0, _gf(self.fc_t2_yaw_var, 19.6))),
                3: max(-280.0, min(115.0, _gf(self.fc_t3_yaw_var, -11.5))),
            },
            "tray_rs": tray_rs,
            "tray_r": tray_rs[2],
            "use_vision": bool(self.fc_vis_en_var.get()),
            "auto_zero": bool(self.fc_auto_zero_var.get()),
        }

    def _fc_toggle_tray_preset_136(self):
        """One-click full-station ±13.6 deg toggle via STM32 crane_yaw_off (0.000 <-> -13.600).

        Keeping logical T1/T2/T3 = 51.9/19.6/-11.5 fixed and shifting crane_yaw_off = -13.6 deg
        automatically shifts Trays (65.5/33.2/2.1) AND all work-side poses (Turntable, Rough, Storage)!
        """
        self.fc_tray_preset_b = not self.fc_tray_preset_b
        self.fc_t1_yaw_var.set("51.9")
        self.fc_t2_yaw_var.set("19.6")
        self.fc_t3_yaw_var.set("-11.5")
        if self.fc_tray_preset_b:
            self.fc_yaw_off_var.set("-13.600")
            self.fc_tray_preset_btn.config(text="🔄 档位B (全工位+13.6°)", bg="#d35400")
            tag = "档位B (全工位+13.6°, yaw_off=-13.6° -> 盘实际65.5/33.2/2.1°)"
        else:
            self.fc_yaw_off_var.set("0.000")
            self.fc_tray_preset_btn.config(text="🔄 档位A (全工位+0°)", bg="#34495e")
            tag = "档位A (标准+0°, yaw_off=0.0° -> 盘实际51.9/19.6/-11.5°)"
        self._fc_ui_log(f"[全工位±13.6°切换] 已切换至 {tag}", "ok")
        if self.ser is not None:
            self._fc_apply_yaw_params()

    def _fc_apply_yaw_params(self):
        if self.ser is None:
            messagebox.showwarning("未连接串口", "请先连接串口 (COM3)。")
            return
        cfg = self._fc_read_cfg()
        self.send_cmd(f"PARAM SET crane_yaw_ratio {cfg['yaw_ratio']:.4f}")
        self.send_cmd(f"PARAM SET crane_backlash {cfg['yaw_backlash']:.2f}")
        self.send_cmd(f"PARAM SET tray1_yaw {cfg['tray_yaws'][1]:.2f}")
        self.send_cmd(f"PARAM SET tray2_yaw {cfg['tray_yaws'][2]:.2f}")
        self.send_cmd(f"PARAM SET tray3_yaw {cfg['tray_yaws'][3]:.2f}")
        self.send_cmd(f"PARAM SET tray_r {cfg['tray_r']:.2f}")
        try:
            yoff = max(-15.0, min(15.0, float(self.fc_yaw_off_var.get().strip())))
        except ValueError:
            yoff = 0.0
            self.fc_yaw_off_var.set("0.00")
        self.send_cmd(f"PARAM SET crane_yaw_off {yoff:.3f}")
        self._fc_ui_log(
            f"已下发 Yaw 参数: ratio={cfg['yaw_ratio']:.4f}, backlash={cfg['yaw_backlash']:.2f}°, yaw_off={yoff:+.3f}°, "
            f"T1/T2/T3={cfg['tray_yaws'][1]:.1f}/{cfg['tray_yaws'][2]:.1f}/{cfg['tray_yaws'][3]:.1f}°, R={cfg['tray_r']:.1f}mm",
            "ok",
        )

    def _wifi_start_tray_cal_preview(self):
        off_r, off_f = self._get_cam_offset_mm()
        cfg = self._fc_read_cfg()
        # Camera height above tray cup rim (102.8 mm): at Z=-60mm -> ~190.7mm; scales linearly with z_safe
        depth_mm = 190.7 + (-60.0 - cfg["z_safe"])
        self._send_wifi_cmd({
            "cmd": "mode",
            "unit": 10,
            "cam_off_r_mm": off_r,
            "cam_off_f_mm": off_f,
            "tray_depth_mm": round(depth_mm, 1),
            "cam_flip": bool(self.fc_cam_flip_var.get()),
        })
        self._log(f"[白托盘标定] 已切换 Jetson 至 0x0A 白托盘RANSAC拟合模式 (右偏={off_r:+.1f}mm, 深={depth_mm:.1f}mm)\n", "ok")

    def _fc_visual_cal_yaw_tray2(self):
        """One-click Scheme-2 automatic Yaw zero calibration using white Tray 2 RANSAC circle fitting via Jetson."""
        if self.fc_running:
            messagebox.showinfo("提示", "整车联调正在运行中，请先停止再执行视觉校准。")
            return
        if self.ser is None:
            messagebox.showwarning("未连接串口", "请先连接主控串口 (COM3)。")
            return
        if self.wifi_sock is None:
            messagebox.showwarning("未连接 Jetson 图传", "请先在 Tab 5 连接 Jetson Wi-Fi 图传 (192.168.137.100:9200)。")
            return

        cfg = self._fc_read_cfg()
        off_r, off_f = self._get_cam_offset_mm()
        depth_mm = 190.7 + (-60.0 - cfg["z_safe"])
        ty2 = cfg["tray_yaws"][2]
        tr = cfg["tray_rs"][2]
        zs = cfg["z_safe"]
        claw_wide = cfg["claw_open_wide"]
        # Always reset STM32 & GUI crane_yaw_off to 0.0 before Pass 1 so stale offsets across GUI restarts never fight!
        cur_off = 0.0
        self.fc_yaw_off_var.set("0.000")
        self.send_cmd("PARAM SET crane_yaw_off 0.000")

        if self.last_state == "DISARMED":
            self.send_cmd("ARM")
        self._fc_ui_log(
            f"[🎯 方案2·白托盘视觉校准Yaw] 开始: Z={zs:.1f}mm, 爪大张={claw_wide}us, T2=({ty2:.1f}°, R={tr:.1f}mm), 相机右偏={off_r:+.1f}mm",
            "info",
        )
        self._fc_ui_status("白托盘 RANSAC 视觉校准 Yaw 中...", "#16a085")

        def _worker():
            nonlocal cur_off
            try:
                self.fc_crane_timeout_s = cfg["crane_timeout_s"]
                # Temporarily ensure crisp crane speed during calibration even if GUI is at 0.33x
                for k, v in (
                    ("crane_yaw_rpm", max(150, cfg["crane_yaw_rpm"])),
                    ("crane_r_rpm", max(240, cfg["crane_r_rpm"])),
                    ("crane_z_rpm", max(300, cfg["crane_z_rpm"])),
                    ("crane_acc", max(150, cfg["crane_acc"])),
                ):
                    self.after(0, lambda kk=k, vv=v: self.send_cmd(f"PARAM SET {kk} {vv}"))
                time.sleep(0.08)
                # 1. Lift Z FIRST (keep claw closed while leaving Z=0 tray rim!), then open claw mid-lift once Z <= -20mm
                cy, cr = self._fc_live_crane_yr(0.0, 0.0)
                cz = float(self.telem.get("cz", "0")) if self.telem else 0.0
                claw_opened = False
                if cz > zs + 2.0:
                    self.after(0, lambda y=cy, r=cr: self.send_cmd(f"CRANE DIRECT {y:.2f} {r:.2f} {zs:.2f}"))
                    t_z = time.monotonic()
                    while time.monotonic() - t_z < 5.0:
                        time.sleep(0.08)
                        if self.telem:
                            try:
                                cur_z = float(self.telem.get("cz", "999"))
                                cur_cr = int(self.telem.get("cr", "0"))
                                if not claw_opened and cur_z <= -20.0:
                                    claw_opened = True
                                    self.after(0, lambda: self.send_cmd(f"CRANE CLAW {claw_wide}"))
                                if cur_cr == 0 and abs(cur_z - zs) < 2.5:
                                    break
                            except ValueError:
                                pass
                    time.sleep(0.15)
                if not claw_opened:
                    self.after(0, lambda: self.send_cmd(f"CRANE CLAW {claw_wide}"))
                    time.sleep(0.35)

                # Switch Jetson to white-tray RANSAC mode (unit 0x0A)
                self.after(0, lambda: self._send_wifi_cmd({
                    "cmd": "mode", "unit": 10,
                    "cam_off_r_mm": off_r, "cam_off_f_mm": off_f,
                    "tray_depth_mm": round(depth_mm, 1),
                    "cam_flip": bool(self.fc_cam_flip_var.get()),
                }))
                time.sleep(0.25)

                def _send_and_wait_pose(tgt_y, tgt_r, tgt_z, timeout_s=8.0):
                    t_cmd = time.monotonic()
                    self.after(0, lambda y=tgt_y, r=tgt_r, z=tgt_z: self.send_cmd(f"CRANE DIRECT {y:.2f} {r:.2f} {z:.2f}"))
                    saw_busy = False
                    while True:
                        time.sleep(0.06)
                        dt = time.monotonic() - t_cmd
                        if dt >= timeout_s:
                            return
                        if self.telem:
                            try:
                                cr_st = int(self.telem.get("cr", "0"))
                                if cr_st in (1, 2):
                                    saw_busy = True
                                fresh = (self.telem_rx_t > t_cmd + 0.12)
                                y_now = float(self.telem.get("cy", "999"))
                                r_now = float(self.telem.get("cr_r", "999"))
                                z_now = float(self.telem.get("cz", "999"))
                                near = (abs(y_now - tgt_y) < 1.2 and abs(r_now - tgt_r) < 1.8 and abs(z_now - tgt_z) < 1.8)
                                if (saw_busy and cr_st == 0 and fresh and near) or (not saw_busy and dt >= 0.45 and cr_st == 0 and fresh and near):
                                    return
                            except ValueError:
                                pass

                def _goto_t2_ccw(allow_direct=False):
                    """CCW (+Yaw) anti-backlash approach to Tray 2 (skip redundant stop if already <= ty2-10 deg)."""
                    cur_y_live, _ = self._fc_live_crane_yr(ty2, tr)
                    if not (allow_direct and cur_y_live <= ty2 - 10.0):
                        pre_y = ty2 - 15.0
                        _send_and_wait_pose(pre_y, tr, zs, timeout_s=6.0)
                        time.sleep(0.06)
                    _send_and_wait_pose(ty2, tr, zs, timeout_s=8.0)

                time.sleep(0.15)  # ensure initial PARAM SET crane_yaw_off 0.000 took effect before Pass 1
                last_med_dy = 999.0
                for p_idx in (1, 2, 3, 4):
                    _goto_t2_ccw(allow_direct=(p_idx == 1))
                    time.sleep(0.25)  # mast settle before snapping fresh frames

                    # Collect 3 strictly-fresh RANSAC frames received AFTER settle
                    samples_dy = []
                    samples_dr = []
                    samples_du = []
                    last_wt = None
                    t_collect = time.monotonic()
                    last_ts = t_collect
                    while len(samples_dy) < 3 and (time.monotonic() - t_collect) < 3.0:
                        meta = self._fc_fresh_vision(max_age_s=0.6)
                        frame_t = self.wifi_last_meta_t
                        if meta and meta.get("unit") == 10 and frame_t > last_ts:
                            last_ts = frame_t
                            wt = (meta.get("detections") or {}).get("white_tray") or {}
                            tc = (meta.get("computed") or {}).get("tray_cal") or {}
                            if wt.get("valid") and tc and float(wt.get("coverage_deg", 0.0)) >= 120.0:
                                samples_dy.append(float(tc["est_yaw_err_deg"]))
                                samples_dr.append(float(tc["est_r_err_mm"]))
                                samples_du.append(float(tc["du_px"]))
                                last_wt = wt
                        time.sleep(0.05)

                    if len(samples_dy) < 2:
                        raise RuntimeError(
                            f"第{p_idx}轮未稳定拟合到白色2号托盘圆（请检查Tab5画面中T2是否在白框内、光线是否过曝，且Jetson已更新代码）"
                        )
                    samples_dy.sort()
                    samples_dr.sort()
                    samples_du.sort()
                    med_dy = samples_dy[len(samples_dy) // 2]
                    med_dr = samples_dr[len(samples_dr) // 2]
                    med_du = samples_du[len(samples_du) // 2]
                    last_med_dy = med_dy

                    if abs(med_dy) > 10.0:
                        raise RuntimeError(f"视觉测得 Yaw 偏差过大 ({med_dy:+.2f}° > 10°)，已拦截保护，请先按刻线粗对零！")

                    cur_off = max(-15.0, min(15.0, cur_off + med_dy))
                    self.after(0, lambda v=cur_off: self.fc_yaw_off_var.set(f"{v:.3f}"))
                    self.after(0, lambda v=cur_off: self.send_cmd(f"PARAM SET crane_yaw_off {v:.3f}"))
                    arc_mm = abs(math.radians(med_dy)) * 172.0
                    self._fc_ui_log(
                        f"  [Pass {p_idx}] mode={last_wt.get('mode')} cov={last_wt.get('coverage_deg'):.0f}° "
                        f"rmse={last_wt.get('rmse_px'):.2f}px du={med_du:+.1f}px -> "
                        f"dYaw={med_dy:+.3f}° ({arc_mm:.2f}mm), dR={med_dr:+.1f}mm | 累计 crane_yaw_off={cur_off:+.3f}°",
                        "ok",
                    )
                    time.sleep(0.20)  # wait for STM32 to apply new crane_yaw_off & refresh telemetry
                    if abs(med_dy) < 0.25:
                        break

                if abs(last_med_dy) > 0.35:
                    raise RuntimeError(f"4轮迭代后仍未收敛 (残余 dYaw={last_med_dy:+.2f}°)，请检查电机或相机是否晃动后重试")

                # Skip redundant final move if already within 0.25 deg (< 0.7 mm) of T2 center
                if abs(last_med_dy) >= 0.25:
                    _goto_t2_ccw()
                self._fc_ui_status(f"白托盘校准完成! crane_yaw_off = {cur_off:+.3f}° (残余 {last_med_dy:+.2f}°)", "#27ae60")
                self._fc_ui_log(f"[✅ Yaw 视觉自校准完成] 已写入主控 crane_yaw_off={cur_off:+.3f}° (残余 {last_med_dy:+.2f}°)，可直接点「测T1/T2/T3」复核！", "ok")
            except Exception as exc:
                self._fc_ui_status(f"白托盘校准失败: {exc}", "#c0392b")
                self._fc_ui_log(f"[❌ 白托盘校准失败] {exc}", "err")

        threading.Thread(target=_worker, daemon=True).start()

    def _fc_quick_test_tray(self, slot: int):
        """Move crane safely over Tray slot (1/2/3) to tune exact Yaw/R & drop-height alignment.

        When '测盘模拟工作侧回盘' is checked, swings to -155 deg first so real long-travel harness/backlash state matches actual runs!
        """
        if self.fc_running:
            messagebox.showinfo("提示", "整车联调正在运行中，请先停止再单测托盘。")
            return
        if self.ser is None:
            messagebox.showwarning("未连接串口", "请先连接串口 (COM3)。")
            return
        cfg = self._fc_read_cfg()
        ty = max(-280.0, min(115.0, cfg["tray_yaws"][slot] + cfg["tray_place_yaw"]))
        tr = cfg["tray_rs"][slot]
        zs = cfg["z_safe"]
        z_drop = max(-64.0, cfg["z_tray"] - cfg["tray_drop_lift"])
        from_work = bool(self.fc_test_from_work_var.get())
        do_drop = bool(self.fc_test_tray_drop_var.get())
        self._fc_apply_yaw_params()
        if self.last_state == "DISARMED":
            self.send_cmd("ARM")
        self._fc_ui_log(
            f"[快速对准托盘{slot}] {'模拟工作侧(-155°→盘)' if from_work else '原地CCW消隙'} -> "
            f"Yaw={ty:.2f}° (含放盘偏{cfg['tray_place_yaw']:+.2f}°), R={tr:.1f}mm"
            + (f", 下探放盘高 Z={z_drop:.1f}mm" if do_drop else " (高空不下降)"),
            "info",
        )

        def _wait_pose(wy, wr, wz, max_s=6.0):
            t_p = time.monotonic()
            while time.monotonic() - t_p < max_s:
                time.sleep(0.08)
                if self.telem:
                    try:
                        if (int(self.telem.get("cr", "0")) == 0
                                and abs(float(self.telem.get("cy", "999")) - wy) < 2.0
                                and abs(float(self.telem.get("cr_r", "999")) - wr) < 2.0
                                and abs(float(self.telem.get("cz", "999")) - wz) < 2.0):
                            break
                    except ValueError:
                        pass

        def _worker():
            try:
                cy, cr = self._fc_live_crane_yr(0.0, 0.0)
                cz = float(self.telem.get("cz", "0")) if self.telem else 0.0
                if cz > zs + 2.0:
                    self.after(0, lambda: self.send_cmd(f"CRANE DIRECT {cy:.2f} {cr:.2f} {zs:.2f}"))
                    _wait_pose(cy, cr, zs, 5.0)
                if from_work:
                    # Reproduce exact real-match long CCW return from work side (-155 deg, R=0) -> Tray!
                    self.after(0, lambda: self.send_cmd(f"CRANE DIRECT -155.00 0.00 {zs:.2f}"))
                    _wait_pose(-155.0, 0.0, zs, 6.0)
                    time.sleep(0.12)
                else:
                    cy, _ = self._fc_live_crane_yr(cy, cr)
                    if cy > ty - 3.0:
                        pre_y = ty - 15.0
                        self.after(0, lambda py=pre_y: self.send_cmd(f"CRANE DIRECT {py:.2f} {tr:.2f} {zs:.2f}"))
                        _wait_pose(pre_y, tr, zs, 5.0)
                        time.sleep(0.08)
                self.after(0, lambda: self.send_cmd(f"CRANE DIRECT {ty:.2f} {tr:.2f} {zs:.2f}"))
                _wait_pose(ty, tr, zs, 6.0)
                if do_drop:
                    time.sleep(0.10)
                    self.after(0, lambda: self.send_cmd(f"CRANE DIRECT {ty:.2f} {tr:.2f} {z_drop:.2f}"))
            except Exception as exc:
                self._fc_ui_log(f"快速对准托盘失败: {exc}", "err")
        threading.Thread(target=_worker, daemon=True).start()

    def _safe_return_crane_zero(self):
        """Safely return crane to encoder zero (Yaw=0, R=0, Z=0): close claw -> lift Z -> retract R -> Yaw=0 -> Z=0."""
        if self.fc_running:
            messagebox.showinfo("提示", "整车联调正在运行中，请先点「⏹ 停止」再回零。")
            return
        if self.ser is None:
            messagebox.showwarning("未连接串口", "请先连接串口 (COM3)。")
            return
        cfg = self._fc_read_cfg()
        zs = cfg["z_safe"]
        if self.last_state == "DISARMED":
            self.send_cmd("ARM")
        self._fc_ui_log(f"[🏠 安全回零] 闭爪({cfg['claw_close']}us) -> 抬Z({zs:.0f}) -> 缩R(0) -> Yaw消隙(-15°→0°) -> 落Z(0)", "info")
        self._fc_ui_status("塔吊安全回零中 (CCW消隙 -> 0°, 0mm, 0mm)...", "#2980b9")

        def _wait_step(step_idx, tgt_y, tgt_r, tgt_z, max_s=12.0):
            t0 = time.monotonic()
            saw_busy = False
            while time.monotonic() - t0 < max_s:
                if self.ser is None or self.last_state == "FAULT":
                    return False
                cr_st = int(self.telem.get("cr", "0")) if self.telem else 0
                if cr_st == 3:
                    self._fc_ui_log(f"[🏠 安全回零] 第{step_idx}步 塔吊报 ERROR，已中止回零", "err")
                    return False
                if cr_st in (1, 2):
                    saw_busy = True
                fresh = (self.telem_rx_t > t0 + 0.12)
                try:
                    ce = int(self.telem.get("ce", "0")) if self.telem else 0
                    cur_y = float(self.telem.get("cy", tgt_y))
                    cur_r = float(self.telem.get("cr_r", tgt_r))
                    cur_z = float(self.telem.get("cz", tgt_z))
                    near = (
                        (not (ce & 1) or abs(cur_y - tgt_y) <= 1.2)
                        and (not (ce & 2) or abs(cur_r - tgt_r) <= 1.8)
                        and (not (ce & 4) or abs(cur_z - tgt_z) <= 1.8)
                    )
                except ValueError:
                    near = False
                if (saw_busy and cr_st == 0 and fresh and near) or (not saw_busy and (time.monotonic() - t0) >= 0.45 and cr_st == 0 and fresh and near):
                    dt = time.monotonic() - t0
                    self._fc_ui_log(
                        f"  [回零#{step_idx}] 目标({tgt_y:.1f}°,{tgt_r:.1f},{tgt_z:.1f}) -> 实测({cur_y:.2f}°,{cur_r:.1f},{cur_z:.1f}) [{dt:.2f}s]",
                        "info",
                    )
                    return True
                time.sleep(0.05)
            ly = self.telem.get("cy", "?") if self.telem else "?"
            lr = self.telem.get("cr_r", "?") if self.telem else "?"
            lz = self.telem.get("cz", "?") if self.telem else "?"
            lcr = self.telem.get("cr", "?") if self.telem else "?"
            self._fc_ui_log(
                f"  [⚠ 回零#{step_idx} 超时{max_s:.0f}s!] 目标({tgt_y:.1f}°,{tgt_r:.1f},{tgt_z:.1f}) | 实测({ly}°,{lr},{lz}) cr={lcr}",
                "err",
            )
            return True

        def _do_home():
            try:
                self.after(0, lambda: self.send_cmd(f"CRANE CLAW {cfg['claw_close']}"))
                time.sleep(0.30)
                cy, cr = self._fc_live_crane_yr(0.0, 0.0)
                cz = float(self.telem.get("cz", "0")) if self.telem else 0.0
                self._fc_ui_log(f"  [回零起点] 实测({cy:.2f}°, R={cr:.1f}mm, Z={cz:.1f}mm)", "info")
                steps = []
                if cz > zs + 1.5:
                    steps.append((cy, cr, zs))
                if abs(cr) > 1.5:
                    steps.append((cy, 0.0, zs))
                if cy > -3.0:
                    # CCW (+Yaw) anti-backlash approach to 0°: overshoot CW to -15°, then approach 0° strictly CCW!
                    steps.append((-15.0, 0.0, zs))
                    steps.append((0.0, 0.0, zs))
                elif abs(cy) > 0.3:
                    # Already < -3° (e.g. from work side -155°): moving to 0° is already pure CCW (+Yaw)
                    steps.append((0.0, 0.0, zs))
                steps.append((0.0, 0.0, 0.0))
                for s_idx, (ty, tr, tz) in enumerate(steps, start=1):
                    self.after(0, lambda y=ty, r=tr, z=tz: self.send_cmd(f"CRANE DIRECT {y:.2f} {r:.2f} {z:.2f}"))
                    if not _wait_step(s_idx, ty, tr, tz):
                        return
                    time.sleep(0.08)
                fy, fr = self._fc_live_crane_yr(0.0, 0.0)
                fz = float(self.telem.get("cz", "0")) if self.telem else 0.0
                self._fc_ui_log(f"[🏠 安全回零] 完成 (CCW消隙) | 最终编码器: Yaw={fy:.2f}°, R={fr:.1f}mm, Z={fz:.1f}mm", "ok")
                self._fc_ui_status(f"安全回零完成 (Yaw={fy:.2f}°, R={fr:.1f}, Z={fz:.1f})", "#27ae60")
            except Exception as exc:
                self._fc_ui_log(f"[🏠 安全回零] 异常: {exc}", "err")

        threading.Thread(target=_do_home, daemon=True).start()

    def _tab2_crane_goto_ccw(self):
        """Tab 2 safe move: lift Z -> CCW (+Yaw) anti-backlash approach if moving CW -> target R/Z."""
        if self.fc_running:
            messagebox.showinfo("提示", "整车联调正在运行中，请先停止再手动移动。")
            return
        if self.ser is None:
            messagebox.showwarning("未连接串口", "请先连接串口 (COM3)。")
            return
        try:
            ty = max(-280.0, min(115.0, float(self.cy_var.get().strip())))
            tr = max(0.0, min(142.0, float(self.cr_var.get().strip())))
            z_hi = 38.0 if (tr < 68.0 or ((ty > -105.0 or ty < -215.0) and tr < 110.0)) else 95.0
            tz = max(-64.0, min(z_hi, float(self.cz_var.get().strip())))
        except ValueError:
            messagebox.showerror("参数错误", "请输入有效的 Yaw / R / Z 数值。")
            return
        cfg = self._fc_read_cfg()
        zs = cfg["z_safe"]
        if self.last_state == "DISARMED":
            self.send_cmd("ARM")

        def _wait_pose(wy, wr, wz, max_s=10.0):
            t0 = time.monotonic()
            saw_busy = False
            while time.monotonic() - t0 < max_s:
                if self.ser is None or self.last_state == "FAULT":
                    return False
                cr_st = int(self.telem.get("cr", "0")) if self.telem else 0
                if cr_st == 3:
                    return False
                if cr_st in (1, 2):
                    saw_busy = True
                fresh = (self.telem_rx_t > t0 + 0.12)
                try:
                    near = (
                        abs(float(self.telem.get("cy", wy)) - wy) <= 1.2
                        and abs(float(self.telem.get("cr_r", wr)) - wr) <= 1.8
                        and abs(float(self.telem.get("cz", wz)) - wz) <= 1.8
                    )
                except ValueError:
                    near = False
                if (saw_busy and cr_st == 0 and fresh and near) or (not saw_busy and (time.monotonic() - t0) >= 0.45 and cr_st == 0 and fresh and near):
                    return True
                time.sleep(0.05)
            return True

        def _worker():
            cy, cr = self._fc_live_crane_yr(ty, tr)
            cz = float(self.telem.get("cz", "0")) if self.telem else 0.0
            steps = []
            if cz > zs + 1.5 and (abs(ty - cy) > 0.3 or abs(tr - cr) > 1.5):
                steps.append((cy, cr, zs))
            if ty < cy - 0.25:
                pre_y = max(-278.0, ty - 12.0)
                if pre_y < ty - 1.0:
                    steps.append((pre_y, tr, zs))
            if abs(ty - cy) > 0.25 or abs(tr - cr) > 1.0 or (steps and abs(tz - zs) > 1.0):
                steps.append((ty, tr, zs))
            if abs(tz - zs) > 1.0 or not steps:
                steps.append((ty, tr, tz))
            for wy, wr, wz in steps:
                self.after(0, lambda y=wy, r=wr, z=wz: self.send_cmd(f"CRANE DIRECT {y:.2f} {r:.2f} {z:.2f}"))
                if not _wait_pose(wy, wr, wz):
                    return
                time.sleep(0.06)

        threading.Thread(target=_worker, daemon=True).start()

    def _toggle_pause_full_sim2real(self):
        if not self.fc_running:
            return
        if not self.fc_pause_evt.is_set():
            self.fc_pause_evt.set()
            self.fc_pause_btn.config(text="▶ 继续")
            self._fc_ui_status("已暂停 (点「▶ 继续」恢复，或点「⏹ 停止」)", "#e67e22")
            self._fc_ui_log("用户手动暂停联调", "info")
        else:
            self.fc_pause_evt.clear()
            self.fc_step_evt.set()
            self.fc_pause_btn.config(text="⏸ 暂停")
            self._fc_ui_status("运行中...", "#27ae60")

    def _fc_step_continue(self):
        self.fc_pause_evt.clear()
        self.fc_step_evt.set()
        self.fc_next_btn.config(state=tk.DISABLED)

    def _stop_full_sim2real(self, reason: str, is_err: bool = False, send_stop: bool = True):
        self.fc_stop_evt.set()
        self.fc_pause_evt.clear()
        self.fc_step_evt.set()
        was = self.fc_running
        self.fc_running = False
        if send_stop and self.ser is not None:
            self.send_cmd("VEL 0 0 0 0")
            self.send_cmd("CRANE STOP")
        def _ui_reset():
            self.fc_start_btn.config(state=tk.NORMAL)
            self.fc_pause_btn.config(state=tk.DISABLED, text="⏸ 暂停")
            self.fc_next_btn.config(state=tk.DISABLED)
            self.fc_stop_btn.config(state=tk.DISABLED)
            if was:
                self.fc_status_lbl.config(text=reason, foreground="#c0392b" if is_err else "#27ae60")
        self.after(0, _ui_reset)
        if was:
            self._fc_ui_log(f"联调结束: {reason}", "err" if is_err else "ok")

    # ---------------- Worker-Thread Safe Primitives ----------------
    def _fc_check_abort(self):
        if self.fc_stop_evt.is_set():
            raise InterruptedError("已中止")
        if self.ser is None:
            raise RuntimeError("串口已断开")
        if self.last_state == "FAULT":
            raise RuntimeError("主控进入 FAULT 状态")
        if self.fc_last_err and not self.fc_last_err.startswith("ERR DISARMED"):
            err = self.fc_last_err
            self.fc_last_err = ""
            raise RuntimeError(f"下位机返回错误: {err}")

    def _fc_sleep(self, sec: float):
        end_t = time.monotonic() + max(0.0, sec)
        while time.monotonic() < end_t:
            self._fc_check_abort()
            if self.fc_pause_evt.is_set():
                time.sleep(0.05)
                end_t = time.monotonic() + max(0.0, end_t - time.monotonic())
            else:
                time.sleep(min(0.04, max(0.005, end_t - time.monotonic())))

    def _fc_send(self, cmd: str):
        self._fc_check_abort()
        for attempt in range(4):
            self.fc_last_err = ""
            self.fc_ack_line = ""
            self.fc_ack_evt.clear()
            done_evt = threading.Event()
            def _do():
                self.send_cmd(cmd)
                done_evt.set()
            self.after(0, _do)
            done_evt.wait(timeout=2.0)
            # Wait cleanly for STM32 OK/ERR reply so commands never flood UART RX
            got_ack = self.fc_ack_evt.wait(timeout=0.8)
            if got_ack and self.fc_ack_line == "ERR LINE" and attempt < 2:
                self._fc_ui_log(f"串口回传 ERR LINE，自动重发一次: {cmd}", "info")
                time.sleep(0.06)
                continue
            if got_ack and self.fc_ack_line == "ERR BUSY" and attempt < 3:
                self._fc_ui_log(f"下位机尚在运动(ERR BUSY)，等待 0.25s 后重发: {cmd}", "info")
                self._fc_sleep(0.25)
                continue
            if got_ack and self.fc_ack_line.startswith("ERR") and not self.fc_ack_line.startswith("ERR DISARMED"):
                raise RuntimeError(f"下位机返回错误: {self.fc_ack_line} ({cmd})")
            return

    def _fc_wait_chassis_done(self, timeout_s: float = 25.0, min_dur_s: float = 0.0):
        t0 = time.monotonic()
        saw_busy = False
        fallback_s = max(0.85, float(min_dur_s) + 0.55)
        while True:
            self._fc_check_abort()
            st = self.last_state
            fresh = (self.telem_rx_t > t0 + 0.12)
            if st == "BUSY":
                saw_busy = True
            dt = time.monotonic() - t0
            if (saw_busy and st == "ARMED" and fresh) or (not saw_busy and dt >= fallback_s and st == "ARMED"):
                return
            if st == "DISARMED" and dt > 0.5:
                raise RuntimeError("底盘运动中意外变为 DISARMED")
            if dt > timeout_s:
                raise TimeoutError(f"底盘运动超时 ({timeout_s:.0f}s)")
            time.sleep(0.05)

    def _fc_wait_crane_done(self, timeout_s: float = 8.0, tgt_y=None, tgt_r=None, tgt_z=None):
        t0 = time.monotonic()
        saw_busy = False
        while True:
            self._fc_check_abort()
            cr = int(self.telem.get("cr", "0")) if self.telem else 0
            if cr == 3:
                raise RuntimeError("塔吊进入 ERROR 状态 (可点「解除堵转」后重试)")
            if cr in (1, 2):
                saw_busy = True
            dt = time.monotonic() - t0
            fresh = (self.telem_rx_t > t0 + 0.06)
            near = True
            if self.telem:
                try:
                    ce = int(self.telem.get("ce", "0"))
                    if tgt_y is not None and (ce & 1) and "cy" in self.telem and abs(float(self.telem["cy"]) - tgt_y) > 2.5:
                        near = False
                    if tgt_r is not None and (ce & 2) and "cr_r" in self.telem and abs(float(self.telem["cr_r"]) - tgt_r) > 2.5:
                        near = False
                    if tgt_z is not None and (ce & 4) and "cz" in self.telem and abs(float(self.telem["cz"]) - tgt_z) > 2.5:
                        near = False
                except ValueError:
                    pass
            if (saw_busy and cr == 0 and fresh) or (not saw_busy and dt >= 0.16 and cr == 0 and near):
                return
            if dt > timeout_s:
                raise TimeoutError(f"塔吊动作超时 ({timeout_s:.0f}s)")
            time.sleep(0.03)

    def _fc_crane_direct(self, yaw_deg: float, r_mm: float, z_mm: float, settle_s: float = 0.08,
                         ccw_anti_backlash: bool = True, overshoot_deg: float = 12.0):
        y = max(-280.0, min(115.0, float(yaw_deg)))
        r = max(0.0, min(142.0, float(r_mm)))
        z_hi = 38.0 if (r < 68.0 or ((y > -105.0 or y < -215.0) and r < 110.0)) else 95.0
        z = max(-64.0, min(z_hi, float(z_mm)))
        # Global CCW (+Yaw) mechanical backlash elimination on every CW (-Yaw) move at safe height!
        if ccw_anti_backlash and z <= -40.0:
            live_y, _ = self._fc_live_crane_yr(y, r)
            if y < live_y - 0.25:
                pre_y = max(-278.0, y - float(overshoot_deg))
                if pre_y < y - 1.0:
                    self._fc_send(f"CRANE DIRECT {pre_y:.2f} {r:.2f} {z:.2f}")
                    self._fc_wait_crane_done(
                        timeout_s=getattr(self, "fc_crane_timeout_s", 16.0), tgt_y=pre_y, tgt_r=r, tgt_z=z
                    )
                    if settle_s > 0:
                        self._fc_sleep(min(0.04, settle_s))
        self._fc_send(f"CRANE DIRECT {y:.2f} {r:.2f} {z:.2f}")
        self._fc_wait_crane_done(timeout_s=getattr(self, "fc_crane_timeout_s", 16.0), tgt_y=y, tgt_r=r, tgt_z=z)
        if settle_s > 0:
            self._fc_sleep(settle_s)

    def _fc_ensure_safe_z(self, z_safe: float):
        """Lift Z vertically to z_safe FIRST if currently below safe height (prevents sweeping trays on Yaw!)."""
        cy, cr = self._fc_live_crane_yr(0.0, 0.0)
        try:
            cz = float(self.telem.get("cz", "0")) if self.telem else 0.0
        except ValueError:
            cz = 0.0
        if cz > z_safe + 2.0:
            self._fc_crane_direct(cy, cr, z_safe, settle_s=0.08)

    def _fc_claw(self, us: int, settle_s: float = 0.30):
        us = max(1479, min(2100, int(us)))
        self._fc_send(f"CRANE CLAW {us}")
        self._fc_sleep(settle_s)

    def _fc_set_vision_mode(self, unit: int, color_name: str = None):
        cmd = {"cmd": "mode", "unit": int(unit)}
        if color_name in ("red", "blue", "green"):
            cmd["color"] = color_name
        self._send_wifi_cmd(cmd)
        col_id = {"red": 1, "blue": 2, "green": 3}.get(color_name, 0)
        self._fc_send(f"VIS MODE {int(unit)} {col_id}")
        self._fc_sleep(0.25)

    def _fc_fresh_vision(self, max_age_s: float = 0.8):
        meta = self.wifi_last_meta
        age = time.monotonic() - self.wifi_last_meta_t
        if meta is None or age > max_age_s:
            return None
        return meta

    def _fc_live_crane_yr(self, fallback_y: float, fallback_r: float):
        try:
            ce = int(self.telem.get("ce", "0")) if self.telem else 0
            cy = float(self.telem["cy"]) if ((ce & 1) and "cy" in self.telem) else fallback_y
            cr = float(self.telem["cr_r"]) if ((ce & 2) and "cr_r" in self.telem) else fallback_r
            return cy, cr
        except ValueError:
            return fallback_y, fallback_r

    # ---------------- Real-Field Chassis Navigation ----------------
    def _fc_drive_field(self, tx_mm: float, ty_mm: float, tyaw_deg: float, spd: int, z_safe: float, skip_tuck: bool = False):
        """Drive in real flipped 2400x2400 field (origin bottom-left, W=down at IMU yaw=0, +90=CCW)."""
        ch_to = getattr(self, "fc_chassis_timeout_s", 60.0)
        sc = getattr(self, "fc_speed_scale", 1.0 / 3.0)
        if not skip_tuck:
            # Tuck crane safely to empty work side (R=0, Yaw=-155, Z_safe) before chassis motion
            cy, cr = self._fc_live_crane_yr(-155.0, 0.0)
            cz_cur = float(self.telem.get("cz", "0")) if self.telem else 0.0
            if abs(cz_cur - z_safe) > 1.5:
                self._fc_crane_direct(cy, cr, z_safe, settle_s=0.05)
            if abs(cr) > 1.5:
                self._fc_crane_direct(cy, 0.0, z_safe, settle_s=0.05)
            if abs(cy - (-155.0)) > 1.5 or abs(cr) > 1.5 or abs(cz_cur - z_safe) > 1.5:
                self._fc_crane_direct(-155.0, 0.0, z_safe, settle_s=0.05)

        cx, cy_f, cyaw = self.fc_cur_pose
        # Convert field (dx, dy) into current body-frame W/S/A/D moves using cardinal IMU heading
        def move_delta(dx_f: float, dy_f: float, cur_hdg: float):
            # Body +X (W) in field = (sin(hdg), -cos(hdg)); Body +Y (A) in field = (cos(hdg), sin(hdg))
            rad = math.radians(cur_hdg)
            fwd = dx_f * math.sin(rad) - dy_f * math.cos(rad)
            lft = dx_f * math.cos(rad) + dy_f * math.sin(rad)
            if abs(fwd) >= 15.0:
                key = "W" if fwd > 0 else "S"
                dist_i = int(round(abs(fwd)))
                self._fc_send(f"MOVEC {key} {spd} {dist_i}")
                self._fc_wait_chassis_done(timeout_s=ch_to, min_dur_s=dist_i / max(30.0, float(spd)))
                self._fc_sleep(0.12)
            if abs(lft) >= 15.0:
                key = "A" if lft > 0 else "D"
                dist_i = int(round(abs(lft)))
                self._fc_send(f"MOVEC {key} {spd} {dist_i}")
                self._fc_wait_chassis_done(timeout_s=ch_to, min_dur_s=dist_i / max(30.0, float(spd)))
                self._fc_sleep(0.12)

        dx, dy = tx_mm - cx, ty_mm - cy_f
        move_delta(dx, dy, cyaw)
        self.fc_cur_pose[0], self.fc_cur_pose[1] = tx_mm, ty_mm

        diff_yaw = ((tyaw_deg - cyaw + 180.0) % 360.0) - 180.0
        if abs(diff_yaw) >= 3.0:
            # At slow speed, split 180° turns into two 90° turns so each stays well inside STM32 6s TURN timeout
            if sc < 0.7 and abs(diff_yaw) > 110.0:
                mid_yaw = ((cyaw + diff_yaw * 0.5 + 180.0) % 360.0) - 180.0
                self._fc_send(f"TURN {int(round(mid_yaw))}")
                self._fc_wait_chassis_done(timeout_s=12.0)
                self._fc_sleep(0.15)
            self._fc_send(f"TURN {int(round(tyaw_deg))}")
            self._fc_wait_chassis_done(timeout_s=12.0)
            self._fc_sleep(0.20)
            self.fc_cur_pose[2] = tyaw_deg

    # ---------------- High-Level Crane + Visual Closed-Loop Operations ----------------
    TRAY_YAWS = {1: 51.9, 2: 19.6, 3: -11.5}
    TRAY_R = 2.5
    STANDOFF_MM = 840.0  # optimal 0.84 m standoff (gives +24.8 mm extra R margin under real s0=164.8 mm)
    RING_NOM_BODY = {1: (150.0, -285.0), 2: (0.0, -285.0), 3: (-150.0, -285.0)}
    COLOR_NAME_BY_ID = {1: "red", 2: "blue", 3: "green"}

    def _fc_goto_tray_ccw(self, ty: float, tr: float, z_safe: float):
        """Unidirectional CCW (+Yaw) anti-backlash approach to any fixed tray at z_safe."""
        cy, _ = self._fc_live_crane_yr(-155.0, tr)
        if cy > ty - 3.0:
            self._fc_crane_direct(ty - 15.0, tr, z_safe, settle_s=0.05, ccw_anti_backlash=False)
        self._fc_crane_direct(ty, tr, z_safe, settle_s=0.08, ccw_anti_backlash=False)

    def _fc_goto_work_ccw(self, tgt_y: float, tgt_r: float, z_safe: float, overshoot_deg: float = 12.0, via_r0: bool = True):
        """Unidirectional CCW (+Yaw) anti-backlash approach to any work-side target (rings, stacks, picks).

        Eliminates 2.8~6.5 deg CW mechanical backlash & harness lag on rough/storage placements and IBVS picks!
        """
        cy, _ = self._fc_live_crane_yr(0.0, 0.0)
        pre_y = max(-278.0, tgt_y - overshoot_deg)
        if via_r0:
            if cy > tgt_y - 3.0:
                self._fc_crane_direct(pre_y, 0.0, z_safe, settle_s=0.05, ccw_anti_backlash=False)
            self._fc_crane_direct(tgt_y, 0.0, z_safe, settle_s=0.05, ccw_anti_backlash=False)
            if tgt_r > 0.5:
                self._fc_crane_direct(tgt_y, tgt_r, z_safe, settle_s=0.08, ccw_anti_backlash=False)
        else:
            if cy > tgt_y - 3.0:
                self._fc_crane_direct(pre_y, tgt_r, z_safe, settle_s=0.05, ccw_anti_backlash=False)
            self._fc_crane_direct(tgt_y, tgt_r, z_safe, settle_s=0.08, ccw_anti_backlash=False)

    def _fc_store_into_tray(self, slot: int, cfg: dict):
        """Retract R=0 -> CCW-approach Tray slot (+place Yaw trim, per-tray R) -> drop gently (+drop_lift mm above cup bottom!) -> lift."""
        ty = max(-280.0, min(115.0, cfg["tray_yaws"][slot] + cfg["tray_place_yaw"]))
        tr = cfg["tray_rs"][slot]
        z_drop = max(-64.0, cfg["z_tray"] - cfg["tray_drop_lift"])
        cy, _ = self._fc_live_crane_yr(-155.0, 0.0)
        self._fc_crane_direct(cy, 0.0, cfg["z_safe"], settle_s=0.04)
        self._fc_goto_tray_ccw(ty, tr, cfg["z_safe"])
        self._fc_crane_direct(ty, tr, z_drop, settle_s=0.06)
        self._fc_claw(cfg["claw_open_tray"], settle_s=0.20)
        self._fc_crane_direct(ty, tr, cfg["z_safe"], settle_s=0.04)

    def _fc_pick_from_tray(self, slot: int, cfg: dict):
        """Lift Z_safe -> CCW-approach directly above Tray slot (per-tray R) -> lower -> clamp -> lift."""
        ty = max(-280.0, min(115.0, cfg["tray_yaws"][slot] + cfg["tray_place_yaw"]))
        tr = cfg["tray_rs"][slot]
        self._fc_ensure_safe_z(cfg["z_safe"])
        self._fc_claw(cfg["claw_open_tray"], settle_s=0.18)
        self._fc_goto_tray_ccw(ty, tr, cfg["z_safe"])
        self._fc_crane_direct(ty, tr, cfg["z_tray"], settle_s=0.08)
        self._fc_claw(cfg["claw_close"], settle_s=0.30)
        self._fc_crane_direct(ty, tr, cfg["z_safe"], settle_s=0.08)

    def _fc_place_from_tray_to_body(self, slot: int, bx_mm: float, by_mm: float, z_place: float, cfg: dict, is_stack: bool = False):
        """Collision-free front-only (-yaw) tray unloading: Tray 1/2 extend R=88mm outside tray arc first!"""
        tgt_y, tgt_r = self._r11_ik_body(bx_mm, by_mm, branch="front", closed_jaw=True)
        self._fc_pick_from_tray(slot, cfg)
        ty = cfg["tray_yaws"][slot]
        if slot in (1, 2):
            # Front-only R=88mm bypass outside occupied Trays 2 & 3 (strictly inside [-280, +115] deg!)
            self._fc_crane_direct(ty, 88.0, cfg["z_safe"], settle_s=0.05, ccw_anti_backlash=False)
            self._fc_crane_direct(-50.0, 88.0, cfg["z_safe"], settle_s=0.05, ccw_anti_backlash=False)
            self._fc_crane_direct(-50.0, 0.0, cfg["z_safe"], settle_s=0.05, ccw_anti_backlash=False)
        else:
            self._fc_crane_direct(ty, 0.0, cfg["z_safe"], settle_s=0.05, ccw_anti_backlash=False)
        # Dual-side CCW anti-backlash (-12 deg overshoot at R=0 -> +Yaw approach -> extend R)
        self._fc_goto_work_ccw(tgt_y, tgt_r, cfg["z_safe"], overshoot_deg=12.0, via_r0=True)
        self._fc_crane_direct(tgt_y, tgt_r, z_place, settle_s=0.14 if is_stack else 0.10)
        self._fc_claw(cfg["claw_open_gnd"], settle_s=0.28)
        self._fc_crane_direct(tgt_y, tgt_r, cfg["z_safe"], settle_s=0.05)

    def _fc_ibvs_center_color(self, color_name: str, init_y: float, init_r: float, depth_mm: float, cfg: dict,
                              max_iters: int = 3, tol_px: float = 3.5, fast_turntable: bool = False):
        """Real-camera IBVS centering. For static rings uses CCW anti-backlash; for 4s turntable dwell uses fast 1-step direct mode."""
        cy, cr = init_y, init_r
        if not cfg["use_vision"]:
            return cy, cr
        if not fast_turntable:
            self._fc_set_vision_mode(0x02, color_name)
        for it in range(max_iters):
            meta = None
            t_wait = time.monotonic() + (0.45 if fast_turntable else 0.9)
            wait_after = time.monotonic() + (0.04 if fast_turntable else 0.0)
            while time.monotonic() < t_wait:
                self._fc_check_abort()
                m = self._fc_fresh_vision(max_age_s=0.4)
                pt_cand = (m.get("detections") or {}).get("colors", {}).get(color_name) if m else None
                if pt_cand is not None and (45 <= pt_cand[0] <= 295) and (not fast_turntable or self.wifi_last_meta_t >= wait_after):
                    meta = m
                    break
                time.sleep(0.03 if fast_turntable else 0.05)
            if meta is None:
                self._fc_ui_log(f"IBVS 第{it+1}步未检测到 {color_name}，保留当前坐标 ({cy:.1f}°, {cr:.1f}mm)", "err")
                break
            pt = meta["detections"]["colors"][color_name]
            live_y, live_r = self._fc_live_crane_yr(cy, cr)
            bx, by, err_px = self._fc_pixel_to_body_xy(float(pt[0]), float(pt[1]), depth_mm, live_y, live_r)
            self._fc_ui_log(f"IBVS[{color_name} #{it+1}] px=({pt[0]},{pt[1]}) err={err_px:.1f}px -> body=({bx:+.1f},{by:+.1f})mm", "info")
            if err_px < tol_px:
                break
            try:
                ny, nr = self._r11_ik_body(bx, by, branch="front", closed_jaw=False)
                cy, cr = ny, nr
                # Global CCW anti-backlash inside _fc_crane_direct clears CW deadband on BOTH static & turntable IBVS!
                self._fc_crane_direct(cy, cr, cfg["z_safe"], settle_s=0.04 if fast_turntable else 0.12, overshoot_deg=10.0)
            except ValueError as exc:
                self._fc_ui_log(f"IBVS 目标越界({exc})，停止微调", "err")
                break
        return cy, cr

    def _fc_inspect_3rings(self, zone_label: str, cfg: dict, retry_left: int = 1):
        """Inspect 3 black concentric rings at Rough/Storage via Jetson unit=0x03 & rigid 150 mm fit."""
        ring_map = {k: tuple(v) for k, v in self.RING_NOM_BODY.items()}
        if not cfg["use_vision"]:
            self._fc_ui_log(f"[{zone_label}] 视觉已关闭 -> 使用理论三圆环坐标", "info")
            return ring_map

        nom_y_b = self.RING_NOM_BODY[2][1]
        cy2, cr2 = self._r11_ik_body(0.0, nom_y_b, branch="front", closed_jaw=False)
        self._fc_ensure_safe_z(cfg["z_safe"])
        self._fc_claw(cfg["claw_open_wide"], settle_s=0.20)
        self._fc_goto_work_ccw(cy2, cr2, cfg["z_safe"], overshoot_deg=12.0, via_r0=True)
        self._fc_set_vision_mode(0x03)

        circles = None
        t_lim = time.monotonic() + 2.5
        while time.monotonic() < t_lim:
            self._fc_check_abort()
            m = self._fc_fresh_vision(max_age_s=0.5)
            if m:
                det = m.get("detections") or {}
                c6 = det.get("circles")
                if c6 and len(c6) == 6:
                    circles = [(float(c6[0]), float(c6[1])), (float(c6[2]), float(c6[3])), (float(c6[4]), float(c6[5]))]
                    break
            time.sleep(0.08)

        if not circles:
            self._fc_ui_log(f"[{zone_label}] 2.5s 内未锁齐 3 个黑环 -> 退回理论三环坐标 (可在 Tab5 检查黑环阈值)", "err")
            return ring_map

        live_y, live_r = self._fc_live_crane_yr(cy2, cr2)
        depth_ring = 293.5  # camera Z at Z_safe=-60mm relative to floor z=0
        pts_b = [self._fc_pixel_to_body_xy(u, v, depth_ring, live_y, live_r)[:2] for (u, v) in circles]
        pts_b.sort(key=lambda p: p[0], reverse=True)  # +X = Ring 1, 0 = Ring 2, -X = Ring 3
        p1, p2, p3 = pts_b
        dx13, dy13 = p1[0] - p3[0], p1[1] - p3[1]
        d13 = math.hypot(dx13, dy13)
        if 275.0 <= d13 <= 325.0:
            ux, uy = dx13 / d13, dy13 / d13
            cx_est = (0.6 * (p1[0] - 150.0 * ux) + 2.0 * p2[0] + 1.0 * (p3[0] + 150.0 * ux)) / 3.6
            cy_est = (0.6 * (p1[1] - 150.0 * uy) + 2.0 * p2[1] + 1.0 * (p3[1] + 150.0 * uy)) / 3.6
            ring_map[1] = (cx_est + 150.0 * ux, cy_est + 150.0 * uy)
            ring_map[2] = (cx_est, cy_est)
            ring_map[3] = (cx_est - 150.0 * ux, cy_est - 150.0 * uy)
        else:
            ring_map = {1: p1, 2: p2, 3: p3}

        self._fc_ui_log(
            f"[{zone_label}] 3环视觉锁定(span={d13:.1f}mm): "
            f"R1({ring_map[1][0]:+.1f},{ring_map[1][1]:+.1f}) R2({ring_map[2][0]:+.1f},{ring_map[2][1]:+.1f}) R3({ring_map[3][0]:+.1f},{ring_map[3][1]:+.1f})",
            "ok",
        )
        # Verify reachability; if out of range, perform at most 1 bounded chassis micro-nudge and re-scan
        all_ok = True
        for rid in (1, 2, 3):
            try:
                _, rr = self._r11_ik_body(ring_map[rid][0], ring_map[rid][1], branch="front", closed_jaw=True)
                if rr < 1.0 or rr > 141.0:
                    all_ok = False
            except ValueError:
                all_ok = False
        if not all_ok:
            dx_b = ring_map[2][0] - 0.0
            dy_b = ring_map[2][1] - self.RING_NOM_BODY[2][1]
            if retry_left > 0 and (10.0 <= abs(dx_b) <= 120.0 or 10.0 <= abs(dy_b) <= 120.0):
                self._fc_ui_log(f"[{zone_label}] 停偏过大({dx_b:+.1f},{dy_b:+.1f})mm -> 触发1次底盘微调", "info")
                if 10.0 <= abs(dx_b) <= 120.0:
                    self._fc_send(f"MOVEC {'W' if dx_b > 0 else 'S'} {cfg['nudge_spd']} {int(round(abs(dx_b)))}")
                    self._fc_wait_chassis_done(timeout_s=cfg["chassis_timeout_s"])
                if 10.0 <= abs(dy_b) <= 120.0:
                    self._fc_send(f"MOVEC {'A' if dy_b > 0 else 'D'} {cfg['nudge_spd']} {int(round(abs(dy_b)))}")
                    self._fc_wait_chassis_done(timeout_s=cfg["chassis_timeout_s"])
                return self._fc_inspect_3rings(zone_label + "(复扫)", cfg, retry_left=retry_left - 1)
            self._fc_ui_log(f"[{zone_label}] 视觉环位超出可达域(复扫已用尽或偏差异常) -> 回退理论三环坐标", "err")
            return {k: tuple(v) for k, v in self.RING_NOM_BODY.items()}
        return ring_map

    def _fc_run_turntable_stage(self, batch_num: int, jobs: list, cfg: dict):
        """Distance-robust, fast 4s-dwell S1 visual pickup for 3 strict-order pieces.

        - Watches at Z_safe=-60mm (+7.8mm above spinning pieces) with configurable R_watch (default 25mm)
          and auto-probes R=55mm if nothing is seen for 8s (handles wide parking distance range 2..18 cm!).
        - If the car stopped too close (R < 8mm) or too far (R > 128mm) and '转盘距离自动微调底盘' is ON,
          performs ONE bounded sideways MOVEC (A/D) to place S1 dead-center at R=65mm!
        """
        y_s1, r_s1 = self._r11_ik_body(0.0, -310.0, branch="front", closed_jaw=False)
        watch_r = float(cfg.get("tt_watch_r", 25.0))
        depth_tt = 170.0  # real-hardware calibrated pixel depth (52.5mm / 67px = 0.784 mm/px)
        tray_map = {}
        nudge_done = False

        def goto_watch(r_w: float = None):
            rw = watch_r if r_w is None else float(r_w)
            self._fc_ensure_safe_z(cfg["z_safe"])
            self._fc_claw(cfg["claw_close"], settle_s=0.10)
            self._fc_goto_work_ccw(y_s1, rw, cfg["z_safe"], overshoot_deg=12.0, via_r0=True)

        goto_watch(watch_r)
        if cfg["use_vision"]:
            self._fc_set_vision_mode(0x08)

        for slot, job in enumerate(jobs, start=1):
            cname = self.COLOR_NAME_BY_ID[job["color_id"]]
            self._fc_ui_log(f"[原料区 B{batch_num}] R={watch_r:.0f}mm 监视等待第{slot}颗目标色: {cname} 转入停稳...", "info")
            locked_pt = None
            if cfg["use_vision"]:
                self._fc_set_vision_mode(0x08)
                prev_pt = None
                still_cnt = 0
                saw_fresh = False
                t_start_wait = time.monotonic()
                t_lim = t_start_wait + 60.0
                last_diag_t = 0.0
                last_any_seen_t = t_start_wait
                probed_far = False
                while time.monotonic() < t_lim:
                    self._fc_check_abort()
                    now_m = time.monotonic()
                    m = self._fc_fresh_vision(max_age_s=0.8)
                    if m is None:
                        if now_m - last_diag_t >= 2.0:
                            last_diag_t = now_m
                            age_s = now_m - self.wifi_last_meta_t if self.wifi_last_meta_t > 0 else -1.0
                            self._fc_ui_log(f"[原料区诊断] 未收到新图传帧 (age={age_s:.1f}s)，请检查 Tab5 图传/MaixCAM", "err")
                        time.sleep(0.06)
                        continue
                    cols = (m.get("detections") or {}).get("colors") or {}
                    # Track ANY valid color piece on disc to judge parking distance & auto-probe if parked very far!
                    any_pt = None
                    for c_any in ("red", "green", "blue"):
                        p_any = cols.get(c_any)
                        if p_any is not None and 50 <= p_any[0] <= 295 and 25 <= p_any[1] <= 225:
                            any_pt = (c_any, float(p_any[0]), float(p_any[1]))
                            last_any_seen_t = now_m
                            break
                    if any_pt is None and (not probed_far) and (now_m - last_any_seen_t >= 8.0) and watch_r < 50.0:
                        probed_far = True
                        watch_r = 55.0
                        self._fc_ui_log("[原料区自适应] 8s 未见转盘工件(可能离转盘较远) -> 自动前探监视位至 R=55mm!", "info")
                        self._fc_crane_direct(y_s1, watch_r, cfg["z_safe"], settle_s=0.06)
                        last_any_seen_t = time.monotonic()
                        continue

                    # Early parking-distance check on ANY visible piece: if R < 8mm (too close) or R > 128mm (too far), nudge ONCE!
                    if any_pt is not None and (not nudge_done) and cfg.get("tt_auto_nudge", True):
                        ly_c, lr_c = self._fc_live_crane_yr(y_s1, watch_r)
                        bx_c, by_c, _ = self._fc_pixel_to_body_xy(any_pt[1], any_pt[2], depth_tt, ly_c, lr_c)
                        dx_c, dy_c = bx_c - 22.0, by_c - (-61.305)
                        L_c = math.hypot(dx_c, dy_c)
                        r_est = (math.sqrt(max(0.0, L_c * L_c - 48.6 * 48.6)) - 164.8) if L_c > 50.0 else -30.0
                        if r_est < 8.0 or r_est > 128.0:
                            nudge_done = True
                            delta_r = max(-120.0, min(120.0, 65.0 - r_est))
                            if abs(delta_r) >= 15.0:
                                key_dir = "A" if delta_r > 0 else "D"  # A=away from turntable (+R), D=closer (-R)
                                dist_n = int(round(abs(delta_r)))
                                self._fc_ui_log(
                                    f"[原料区距离自适应] 测得工件 R={r_est:+.1f}mm 偏离舒适区 -> 底盘自动横移 {key_dir} {dist_n}mm 对中至 R≈65mm!",
                                    "info",
                                )
                                self._fc_crane_direct(y_s1, 0.0, cfg["z_safe"], settle_s=0.05)
                                self._fc_send(f"MOVEC {key_dir} {cfg['nudge_spd']} {dist_n}")
                                self._fc_wait_chassis_done(timeout_s=cfg["chassis_timeout_s"], min_dur_s=dist_n / max(40.0, float(cfg["nudge_spd"])))
                                watch_r = 25.0
                                self._fc_crane_direct(y_s1, watch_r, cfg["z_safe"], settle_s=0.05)
                                prev_pt = None
                                still_cnt = 0
                                saw_fresh = False
                                continue

                    raw_pt = cols.get(cname)
                    # Reject outer border artifacts (e.g. left blue floor mat at u < 55)
                    pt = raw_pt if (raw_pt is not None and 50 <= raw_pt[0] <= 295 and 25 <= raw_pt[1] <= 225) else None
                    if now_m - last_diag_t >= 2.0:
                        last_diag_t = now_m
                        self._fc_ui_log(
                            f"[原料区诊断] unit=0x{int(m.get('unit', 0)):02X} arm={m.get('arm_online')} Rw={watch_r:.0f} | "
                            f"R={cols.get('red')} B={cols.get('blue')} G={cols.get('green')} | fresh={saw_fresh} still={still_cnt}",
                            "info",
                        )
                    if pt is None:
                        prev_pt = None
                        still_cnt = 0
                        saw_fresh = True
                        time.sleep(0.05)
                        continue
                    if prev_pt is not None:
                        step_px = math.hypot(pt[0] - prev_pt[0], pt[1] - prev_pt[1])
                        if step_px > 3.5:
                            saw_fresh = True
                            still_cnt = 0
                        else:
                            still_cnt += 1
                    prev_pt = pt
                    if saw_fresh and still_cnt >= 2:
                        locked_pt = (float(pt[0]), float(pt[1]))
                        self._fc_ui_log(f"[原料区 B{batch_num}] 锁定 {cname} 刚转入停稳 px={pt} -> 极速直算坐标抓取!", "ok")
                        break
                    time.sleep(0.05)
                else:
                    raise TimeoutError(f"原料区等待 {cname} 超时 (60s)")
            else:
                self._fc_sleep(1.0)

            tgt_y, tgt_r = y_s1, r_s1
            if locked_pt is not None:
                live_y, live_r = self._fc_live_crane_yr(y_s1, watch_r)
                bx_p, by_p, _ = self._fc_pixel_to_body_xy(locked_pt[0], locked_pt[1], depth_tt, live_y, live_r)
                try:
                    tgt_y, tgt_r = self._r11_ik_body(bx_p, by_p, branch="front", closed_jaw=False)
                except ValueError:
                    # Graceful radial clamp inside [0, 142] instead of blindly jumping to R=80.1mm!
                    dx_p, dy_p = bx_p - 22.0, by_p - (-61.305)
                    L_p = max(50.0, math.hypot(dx_p, dy_p))
                    s_t = math.sqrt(max(1.0, L_p * L_p - 48.6 * 48.6))
                    arm_d = math.degrees(math.atan2(dy_p, dx_p) - math.atan2(48.6, s_t))
                    yd = ((arm_d - 52.374 + 180.0) % 360.0) - 180.0
                    if yd > 100.0:
                        yd -= 360.0
                    tgt_y = max(-280.0, min(115.0, yd))
                    tgt_r = max(0.0, min(142.0, s_t - 164.8))
                    self._fc_ui_log(f"[原料区 B{batch_num}] R略超限({s_t-164.8:+.1f}mm)，已限幅贴边抓取 -> Yaw={tgt_y:.1f}°, R={tgt_r:.1f}mm", "info")
                else:
                    self._fc_ui_log(
                        f"[原料区 B{batch_num}] 视觉反算一步直达 {cname}: body=({bx_p:+.1f},{by_p:+.1f})mm -> Yaw={tgt_y:.2f}°, R={tgt_r:.1f}mm",
                        "info",
                    )

            # Parallel claw-open + single-command CCW-compensated direct jump + 1 fast IBVS check in unit=0x08!
            self._fc_claw(cfg["claw_open_turn"], settle_s=0.02)
            self._fc_crane_direct(tgt_y, tgt_r, cfg["z_safe"], settle_s=0.03, overshoot_deg=10.0)
            cy_p, cr_p = self._fc_ibvs_center_color(
                cname, tgt_y, tgt_r, depth_mm=depth_tt, cfg=cfg, max_iters=1, tol_px=9.0, fast_turntable=True
            )
            self._fc_crane_direct(cy_p, cr_p, cfg["z_turn"], settle_s=0.03)
            self._fc_claw(cfg["claw_close"], settle_s=0.18)
            self._fc_crane_direct(cy_p, cr_p, cfg["z_safe"], settle_s=0.03)
            self._fc_store_into_tray(slot, cfg)
            tray_map[slot] = job
            self._fc_ui_log(f"[原料区 B{batch_num}] 已将 {cname} 放入托盘 {slot}", "ok")
            if slot < 3:
                goto_watch(watch_r)
        return tray_map

    def _fc_run_rough_stage(self, batch_num: int, tray_map: dict, cfg: dict):
        ring_map = self._fc_inspect_3rings(f"粗加工B{batch_num}", cfg)
        # 1. Strict-order unload Tray 1 -> 2 -> 3 with R=88mm front bypass
        for slot in (1, 2, 3):
            job = tray_map[slot]
            rid = job["rough"]
            cname = self.COLOR_NAME_BY_ID[job["color_id"]]
            bx, by = ring_map[rid]
            self._fc_ui_log(f"[粗加工 B{batch_num}] 托盘{slot}({cname}) -> {rid}号环 ({bx:+.1f},{by:+.1f})mm", "info")
            self._fc_place_from_tray_to_body(slot, bx, by, cfg["z_gnd"], cfg, is_stack=False)
        self._fc_sleep(0.25)

        # 2. Strict-order re-pick Ring -> Tray 1 -> 2 -> 3 (with CCW anti-backlash + IBVS top-cap centering)
        for slot in (1, 2, 3):
            job = tray_map[slot]
            rid = job["rough"]
            cname = self.COLOR_NAME_BY_ID[job["color_id"]]
            bx, by = ring_map[rid]
            cy, cr = self._r11_ik_body(bx, by, branch="front", closed_jaw=False)
            self._fc_claw(cfg["claw_open_gnd"], settle_s=0.20)
            self._fc_goto_work_ccw(cy, cr, cfg["z_safe"], overshoot_deg=12.0, via_r0=True)
            cy, cr = self._fc_ibvs_center_color(cname, cy, cr, depth_mm=223.5, cfg=cfg)
            self._fc_crane_direct(cy, cr, cfg["z_gnd"], settle_s=0.08)
            self._fc_claw(cfg["claw_close"], settle_s=0.30)
            self._fc_crane_direct(cy, cr, cfg["z_safe"], settle_s=0.08)
            self._fc_store_into_tray(slot, cfg)
            self._fc_ui_log(f"[粗加工 B{batch_num}] 已回取 {cname} -> 托盘{slot}", "ok")
        return tray_map

    def _fc_run_storage_stage(self, batch_num: int, tray_map: dict, cfg: dict):
        if batch_num == 1:
            ring_map = self._fc_inspect_3rings("暂存底层B1", cfg)
            z_place = cfg["z_gnd"]
            is_stack = False
        else:
            # Batch 2 physical stacking: visually IBVS-locate each Batch-1 top cap with CCW anti-backlash!
            ring_map = {k: tuple(v) for k, v in self.RING_NOM_BODY.items()}
            if cfg["use_vision"]:
                self._fc_ensure_safe_z(cfg["z_safe"])
                self._fc_claw(cfg["claw_open_wide"], settle_s=0.20)
                for job in tray_map.values():
                    rid = job["storage"]
                    cname = self.COLOR_NAME_BY_ID[job["color_id"]]
                    bx0, by0 = ring_map[rid]
                    cy0, cr0 = self._r11_ik_body(bx0, by0, branch="front", closed_jaw=False)
                    self._fc_goto_work_ccw(cy0, cr0, cfg["z_safe"], overshoot_deg=12.0, via_r0=True)
                    cy_f, cr_f = self._fc_ibvs_center_color(cname, cy0, cr0, depth_mm=223.5, cfg=cfg)
                    ring_map[rid] = self._r11_fk_body(cy_f, cr_f)
                    self._fc_ui_log(f"[暂存码垛 B2] 底层 {cname}(环{rid}) 顶面锁定: ({ring_map[rid][0]:+.1f},{ring_map[rid][1]:+.1f})mm", "ok")
            z_place = max(-64.0, cfg["z_gnd"] - 70.0)
            is_stack = True

        for slot in (1, 2, 3):
            job = tray_map[slot]
            rid = job["storage"]
            cname = self.COLOR_NAME_BY_ID[job["color_id"]]
            bx, by = ring_map[rid]
            self._fc_ui_log(f"[暂存 B{batch_num}] 托盘{slot}({cname}) -> {rid}号环 ({'码垛' if is_stack else '底层'} Z={z_place:.1f})", "info")
            self._fc_place_from_tray_to_body(slot, bx, by, z_place, cfg, is_stack=is_stack)

    # ---------------- Main Full-Car Worker Thread ----------------
    def _fc_worker(self, task: dict, cfg: dict):
        t_all = time.monotonic()
        sz = cfg["start_zone"]
        spd = cfg["spd"]
        z_safe = cfg["z_safe"]
        self.fc_cur_pose = [150.0, 150.0, 0.0] if sz == 1 else [150.0, 2250.0, 0.0]
        self.fc_speed_scale = cfg["speed_scale"]
        self.fc_chassis_timeout_s = cfg["chassis_timeout_s"]
        self.fc_crane_timeout_s = cfg["crane_timeout_s"]

        tray_b1 = {i + 1: task["b1"][i] for i in range(3)}
        tray_b2 = {i + 1: task["b2"][i] for i in range(3)}

        try:
            self._fc_ui_status("初始化: 设零/解锁/同步速度参数...", "#2980b9")
            self._fc_ui_log(
                f"启动整车联调 [{self.fc_mode_var.get()}] | 速度={cfg['speed_scale']*100:.0f}% "
                f"(底盘{spd}mm/s, 转向wz≤{cfg['imu_max_wz']}, 塔吊Y/R/Z={cfg['crane_yaw_rpm']}/{cfg['crane_r_rpm']}/{cfg['crane_z_rpm']}rpm, acc={cfg['crane_acc']}) "
                f"| 任务码={task['code']} | 视觉={'开' if cfg['use_vision'] else '关'}",
                "ok",
            )
            # Apply scaled chassis-turn, Yaw calibration & 3-axis crane speeds cleanly via live PARAM SET
            self._fc_send(f"PARAM SET crane_yaw_ratio {cfg['yaw_ratio']:.4f}")
            self._fc_send(f"PARAM SET crane_backlash {cfg['yaw_backlash']:.2f}")
            self._fc_send(f"PARAM SET crane_yaw_rpm {cfg['crane_yaw_rpm']}")
            self._fc_send(f"PARAM SET crane_r_rpm {cfg['crane_r_rpm']}")
            self._fc_send(f"PARAM SET crane_z_rpm {cfg['crane_z_rpm']}")
            self._fc_send(f"PARAM SET crane_acc {cfg['crane_acc']}")
            self._fc_send(f"PARAM SET imu_max_wz {cfg['imu_max_wz']}")
            if cfg["auto_zero"]:
                self._fc_send("IMU ZERO")
                self._fc_send("CRANE ZERO")
                self._fc_sleep(0.25)
            # Always apply crane_yaw_off (AFTER CRANE ZERO too!) so 档位B (-13.6 deg) is never wiped by auto_zero!
            try:
                yoff = max(-15.0, min(15.0, float(self.fc_yaw_off_var.get().strip())))
                self._fc_send(f"PARAM SET crane_yaw_off {yoff:.3f}")
            except ValueError:
                pass
            self._fc_send(f"TASK SET {task['code']}")
            self._fc_send("ARM")
            self._fc_send("BEEP 80")
            self._fc_sleep(0.30)

            for idx, (key, name, _detail) in enumerate(self.fc_steps):
                self._fc_check_abort()
                if self.fc_step_pause_var.get() and idx > 0:
                    self.fc_step_evt.clear()
                    self._fc_ui_status(f"等待确认执行 [{idx+1}/{len(self.fc_steps)}] {name} (点「⏭ 继续下一阶段」)", "#8e44ad")
                    self.after(0, lambda: self.fc_next_btn.config(state=tk.NORMAL))
                    while not self.fc_step_evt.is_set():
                        self._fc_check_abort()
                        time.sleep(0.05)

                t_st = time.monotonic()
                self._fc_ui_row(idx, status="▶ 运行中", dt="0.0s")
                self._fc_ui_status(f"运行中 [{idx+1}/{len(self.fc_steps)}] {name}", "#27ae60")

                standoff_coord = 1200.0 + self.STANDOFF_MM  # 2040.0 mm (STANDOFF=0.84 m -> +24.8 mm R margin)
                if key == "drive_tt1":
                    # Exit Start Zone keeping Yaw=0/R=0 first, then central lane -> Turntable (1200, 340, yaw=+90)
                    exit_y = 340.0 if sz == 1 else standoff_coord
                    self._fc_drive_field(360.0, exit_y, 0.0, spd, z_safe, skip_tuck=True)
                    self._fc_drive_field(1200.0, 340.0, 90.0, spd, z_safe, skip_tuck=False)
                elif key == "tt_b1":
                    tray_b1 = self._fc_run_turntable_stage(1, task["b1"], cfg)
                elif key == "drive_r1":
                    self._fc_drive_field(1200.0, standoff_coord, -90.0, spd, z_safe)
                elif key == "rough_b1":
                    tray_b1 = self._fc_run_rough_stage(1, tray_b1, cfg)
                elif key == "drive_s1":
                    self._fc_drive_field(1200.0, 1200.0, -90.0, spd, z_safe)
                    self._fc_drive_field(standoff_coord, 1200.0, 180.0, spd, z_safe)
                elif key == "stor_b1":
                    self._fc_run_storage_stage(1, tray_b1, cfg)
                elif key == "drive_tt2":
                    self._fc_drive_field(1200.0, 1200.0, 180.0, spd, z_safe)
                    self._fc_drive_field(1200.0, 340.0, 90.0, spd, z_safe)
                elif key == "tt_b2":
                    tray_b2 = self._fc_run_turntable_stage(2, task["b2"], cfg)
                elif key == "drive_r2":
                    self._fc_drive_field(1200.0, standoff_coord, -90.0, spd, z_safe)
                elif key == "rough_b2":
                    tray_b2 = self._fc_run_rough_stage(2, tray_b2, cfg)
                elif key == "drive_s2":
                    self._fc_drive_field(1200.0, 1200.0, -90.0, spd, z_safe)
                    self._fc_drive_field(standoff_coord, 1200.0, 180.0, spd, z_safe)
                elif key == "stor_b2":
                    self._fc_run_storage_stage(2, tray_b2, cfg)
                elif key == "drive_home":
                    self._fc_drive_field(150.0, 1200.0, 0.0, spd, z_safe)
                    home_y = 150.0 if sz == 1 else 2250.0
                    self._fc_drive_field(150.0, home_y, 0.0, spd, z_safe)

                st_dt = time.monotonic() - t_st
                self._fc_ui_row(idx, status="✔ 完成", dt=f"{st_dt:.1f}s")
                self._fc_ui_log(f"完成 [{idx+1}/{len(self.fc_steps)}] {name} ({st_dt:.1f}s)", "ok")

            total_t = time.monotonic() - t_all
            self._fc_send("BEEP 200")
            self._stop_full_sim2real(f"全部完成! 总用时 {total_t:.1f}s", is_err=False, send_stop=False)
        except InterruptedError:
            pass
        except Exception as exc:
            self._stop_full_sim2real(f"中止: {exc}", is_err=True, send_stop=True)

    def _on_close(self):
        self._stop_comp_flow("窗口关闭")
        self._stop_crane_test("窗口关闭", send_stop=False)
        self._stop_full_sim2real("窗口关闭", send_stop=False)
        self._disconnect_wifi()
        if self.ser is not None:
            try:
                if self.last_state in ("ARMED", "BUSY"):
                    self.ser.write(b"!")
                    time.sleep(0.05)
            except Exception:
                pass
            self._disconnect()
        self.destroy()


if __name__ == "__main__":
    app = RobotDebugGUI()
    app.mainloop()
