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

        self.telem = {}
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
            ("5号 旋转 Yaw (°):", self.cy_var, "(R11范围: -270 ~ +270°, 0=抵托盘对角)"),
            ("6号 伸缩 R (mm):", self.cr_var, "(实测限位: 0 ~ 144 mm, 0=前第2凹陷)"),
            ("7号 升降 Z (mm, 0=抵托盘):", self.cz_var, "(R11范围: -60 ~ +95 mm, -60=最顶)"),
        ]):
            ttk.Label(c1, text=lbl).grid(row=idx, column=0, sticky=tk.W, pady=1)
            ent_f = ttk.Frame(c1)
            ent_f.grid(row=idx, column=1, sticky=tk.W, padx=4)
            ttk.Entry(ent_f, textvariable=var, width=9).pack(side=tk.LEFT)
            ttk.Label(ent_f, text=rng, foreground="#2980b9", font=("Microsoft YaHei UI", 8)).pack(side=tk.LEFT, padx=4)

        btn_r = ttk.Frame(c1)
        btn_r.grid(row=3, column=0, columnspan=2, pady=3, sticky=tk.W)
        ttk.Button(btn_r, text="安全移动 (先抬Z)", command=lambda: self.send_cmd(f"CRANE GOTO {self.cy_var.get()} {self.cr_var.get()} {self.cz_var.get()}")).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_r, text="绝对直达 (DIRECT)", command=lambda: self.send_cmd(f"CRANE DIRECT {self.cy_var.get()} {self.cr_var.get()} {self.cz_var.get()}")).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_r, text="填入实时位置", command=self._sync_crane_from_telem).pack(side=tk.LEFT, padx=3)

        # 8-button single-axis RELATIVE step jog + live 3-motor position readout beside it
        jog_wrap = ttk.Frame(c1)
        jog_wrap.grid(row=4, column=0, columnspan=2, sticky=tk.EW, pady=3)

        jog_box = ttk.LabelFrame(jog_wrap, text="单轴相对点动与手爪 (按下即动 · 仅动单轴)", padding=5)
        jog_box.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 6))

        self.step_yaw_var = tk.StringVar(value="30")
        self.step_r_var = tk.StringVar(value="4")
        self.step_z_var = tk.StringVar(value="1")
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
        self.crane_pos_yaw_lbl = ttk.Label(pos_box, text="5号 Yaw: -- °\n范围 -270~+270° [未回读]", font=("Consolas", 9, "bold"), foreground="#7f8c8d")
        self.crane_pos_yaw_lbl.pack(anchor=tk.W, pady=(2, 4))
        self.crane_pos_r_lbl = ttk.Label(pos_box, text="6号 伸缩R: -- mm\n范围 0~144 mm [未回读]", font=("Consolas", 9, "bold"), foreground="#7f8c8d")
        self.crane_pos_r_lbl.pack(anchor=tk.W, pady=4)
        self.crane_pos_z_lbl = ttk.Label(pos_box, text="7号 升降Z: -- mm\n范围 -60~+95 mm [未回读]", font=("Consolas", 9, "bold"), foreground="#7f8c8d")
        self.crane_pos_z_lbl.pack(anchor=tk.W, pady=4)
        self.crane_pos_claw_lbl = ttk.Label(pos_box, text="U23 夹爪: -- us (500~2500)", font=("Consolas", 9), foreground="#2c3e50")
        self.crane_pos_claw_lbl.pack(anchor=tk.W, pady=(4, 2))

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

        self.lim_yaw_min = tk.StringVar(value="-270")
        self.lim_yaw_max = tk.StringVar(value="270")
        self.lim_r_min = tk.StringVar(value="0")
        self.lim_r_max = tk.StringVar(value="144")
        self.lim_z_min = tk.StringVar(value="-60")
        self.lim_z_max = tk.StringVar(value="95")
        self.lim_claw_min = tk.StringVar(value="650")
        self.lim_claw_max = tk.StringVar(value="1650")

        lim_specs = [
            ("5号 Yaw(°):", self.lim_yaw_min, self.lim_yaw_max, "首测建议先改 -180~180；Z>-15mm 时自动禁转防扫托盘"),
            ("6号 R(mm):",  self.lim_r_min,   self.lim_r_max,   "0=蓝齿轮对前第2凹陷(2.5齿=CAD零点), 144=对后第11齿"),
            ("7号 Z(mm):",  self.lim_z_min,   self.lim_z_max,   "-60=最顶安全位, 0=抵托盘零点, +52=地面, +95=最底"),
            ("夹爪(us):",   self.lim_claw_min, self.lim_claw_max, "夹紧~700, 紧凑张~1150, 大张~1550"),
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
        ttk.Label(c1, text="夹爪舵机 PWM (500–2500 us, U23 PF9):").grid(row=7, column=0, columnspan=2, sticky=tk.W)
        self.claw_var = tk.IntVar(value=1550)
        scale = ttk.Scale(c1, from_=500, to=2500, variable=self.claw_var, orient=tk.HORIZONTAL, length=260,
                          command=lambda v: self.claw_lbl.config(text=f"{int(float(v))} us"))
        scale.grid(row=8, column=0, columnspan=2, sticky=tk.EW, pady=2)
        self.claw_lbl = ttk.Label(c1, text="1550 us")
        self.claw_lbl.grid(row=9, column=0, sticky=tk.W)
        ttk.Button(c1, text="下发舵机脉宽", command=lambda: self.send_cmd(f"CRANE CLAW {int(self.claw_var.get())}")).grid(row=9, column=1, sticky=tk.E)

        claw_presets = ttk.Frame(c1)
        claw_presets.grid(row=10, column=0, columnspan=2, pady=3, sticky=tk.W)
        for name, us in [("夹紧(700)", 700), ("托盘(1000)", 1000), ("地面(1150)", 1150), ("转盘(1350)", 1350), ("大张(1550)", 1550)]:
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
            "【发车零点确认 (与 CAD 零点 0.00mm 完全重合 · 严格 ≤ 300×300×400 mm)】\n"
            "  • 发车/设零姿态: Yaw=0° (臂朝左前 +52.4° 对角，左指搭托盘3沿、右指搭托盘2沿) | R=0 mm (蓝齿轮对第2凹陷/2.5齿)\n"
            "                   Z=0 mm (指底轻抵托盘口，通电后7号锁轴承重) | 闭爪(700~1150us)\n"
            "  • 实测铅垂外框:  298.5 × 287.3 × 392.8 mm (合法发车 Yaw 窗口 -9°~+5°，车中心离围栏偏 ~4mm 最居中)\n"
            "【机械活动范围 (M1.5 齿条 43 齿，齿距 4.712 mm，20齿蓝轮 = 94.25 mm/圈)】\n"
            "  • 5号 Yaw 旋转:  -270° ~ +270° (托盘1:+51.2° / 托盘2:+19.3° / 托盘3:-12.8°；工位区 -191°~-123° / 后绕 +169°~+237°)\n"
            "  • 6号 R   伸缩:  0 ~ 144 mm (抓心半径 165.3~305.6 mm；托盘 6.5~7.0 mm 严丝合缝！圆环 72/104/128 mm，转盘 S1/S3≈66/140 mm)\n"
            "  • 7号 Z   升降:  -60 ~ +95 mm (-60=最顶安全位, -38=转盘, -36=托盘, -18=码垛, 0=抵托盘, +52=地面, +95=最底)\n"
            "【安全铁律】发车或点动旋转前，必须先按「Z - 上升↑」抬到 -15 mm 以上（推荐 -60 mm），严禁抵着托盘转 Yaw！"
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
                    self.params[k.strip()] = v.strip()
                    self._refresh_param_tree()
                else:
                    tag = "err" if line.startswith("ERR") else ("ok" if line.startswith("OK") else None)
                    self._log(f"<< {line}\n", tag)
                    if self.flow_running and line.startswith("ERR"):
                        self.flow_last_err = line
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
        self.lim_yaw_min.set("-270")
        self.lim_yaw_max.set("270")
        self.lim_r_min.set("0")
        self.lim_r_max.set("144")
        self.lim_z_min.set("-60")
        self.lim_z_max.set("95")
        self.lim_claw_min.set("650")
        self.lim_claw_max.set("1650")
        self._log("[提示] 已恢复 R11 实测限位范围 (Yaw -270~270°, R 0~144mm, Z -60~+95mm, 爪 650~1650us)\n", "ok")

    def _get_crane_limit(self, axis: str):
        defaults = {
            "yaw":  (self.lim_yaw_min,  self.lim_yaw_max,  -270.0, 270.0),
            "r":    (self.lim_r_min,    self.lim_r_max,       0.0, 144.0),
            "z":    (self.lim_z_min,    self.lim_z_max,     -60.0,  95.0),
            "claw": (self.lim_claw_min, self.lim_claw_max,  650.0, 1650.0),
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
            "yaw": (self.step_yaw_var, "30", "Y", 360.0, "cy",   1, "5号 Yaw",   "°"),
            "r":   (self.step_r_var,   "4",  "R", 200.0, "cr_r", 2, "6号 伸缩R", "mm"),
            "z":   (self.step_z_var,   "1",  "Z", 200.0, "cz",   4, "7号 升降Z", "mm"),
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
                    # Always allow backing back toward [lo, hi]; only block/clamp moving past the boundary
                    if delta > 0:
                        if cur >= hi - 1e-3:
                            self._log(
                                f"[软限位拦截] {ax_name} 当前={cur:.1f}{unit} 已达上限 {hi:g}{unit}，"
                                f"禁止继续正向点动（可反向回退或取消勾选软限位）\n",
                                "err",
                            )
                            return
                        if cur + delta > hi:
                            delta = hi - cur
                            self._log(
                                f"[软限位裁剪] {ax_name} 距上限 {hi:g}{unit} 仅余 {delta:.2f}{unit}，自动裁剪本次步长\n",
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

    def _on_close(self):
        self._stop_comp_flow("窗口关闭")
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
