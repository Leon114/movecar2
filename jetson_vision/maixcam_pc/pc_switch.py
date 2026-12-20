"""Native Windows start/stop window; no inbound listener is opened on the PC."""
import os
import argparse
import subprocess
import time
import tkinter as tk
from tkinter import ttk, messagebox
from pc_controller import Controller
from preview_channel import detection_targets
from compat import perf_counter_ns

MODES = {'绿色物料': 'green', '红绿蓝物料': 'colors',
         '三个色环定位': 'circles', '红绿蓝物料＋色环': 'colors_circles'}
TARGET_LABELS = {'red': '红色', 'green': '绿色', 'blue': '蓝色',
                 'ring1': '左环', 'ring2': '中环', 'ring3': '右环'}
MARKERS = {'red': ('Red', '#ff5252'), 'green': ('Green', '#4ade80'),
           'blue': ('Blue', '#60a5fa'), 'ring1': ('Ring L', '#facc15'),
           'ring2': ('Ring M', '#facc15'), 'ring3': ('Ring R', '#facc15')}


class Switch:
    def __init__(self, root, controller=None):
        self.root, self.controller = root, controller or Controller()
        self.closing = False
        root.title('Jetson 视觉识别')
        root.geometry('1130x680')
        root.minsize(1080, 660)
        root.protocol('WM_DELETE_WINDOW', self.close)
        style = ttk.Style(root)
        style.configure('.', font=('Noto Sans CJK SC', 10))
        frame = ttk.Frame(root, padding=20)
        frame.pack(side='left', fill='both', expand=True)
        ttk.Label(frame, text='Jetson 视觉识别', font=('Noto Sans CJK SC', 18, 'bold')).grid(
            row=0, column=0, columnspan=3, sticky='w', pady=(0, 8))
        ttk.Label(frame, text='先在相机屏幕启动应用，再点击开始。').grid(
            row=1, column=0, columnspan=3, sticky='w', pady=(0, 18))
        self.host = tk.StringVar(value='10.184.132.1')
        self.source = tk.StringVar(value='')
        self.fields = []
        for row, label, variable in ((2, '相机 IP', self.host), (3, '本机 IP（可留空）', self.source)):
            ttk.Label(frame, text=label).grid(row=row, column=0, sticky='w', pady=6)
            entry = ttk.Entry(frame, textvariable=variable, width=20)
            entry.grid(row=row, column=1, columnspan=2, sticky='ew', pady=6)
            self.fields.append(entry)
        self.mode = tk.StringVar(value='绿色物料')
        ttk.Label(frame, text='识别模式').grid(row=4, column=0, sticky='w', pady=6)
        self.mode_select = ttk.Combobox(frame, textvariable=self.mode, values=tuple(MODES),
                                        state='readonly', width=20)
        self.mode_select.grid(row=4, column=1, columnspan=2, sticky='ew', pady=6)
        self.start_button = ttk.Button(frame, text='开始识别', command=self.start)
        self.start_button.grid(row=5, column=0, sticky='ew', padx=(0, 10), pady=8)
        self.stop_button = ttk.Button(frame, text='停止', command=self.stop, state='disabled')
        self.stop_button.grid(row=5, column=1, sticky='ew', pady=8)
        ttk.Button(frame, text='打开结果', command=self.open_results).grid(
            row=5, column=2, sticky='ew', padx=(10, 0), pady=8)
        self.status = tk.StringVar(value='等待开始')
        self.metrics = tk.StringVar(value='帧率 —     往返延迟 —\n坐标 —')
        self.detail = tk.StringVar(value=self.controller.message)
        ttk.Label(frame, textvariable=self.status, font=('Noto Sans CJK SC', 12, 'bold')).grid(
            row=6, column=0, columnspan=3, sticky='w', pady=(12, 8))
        ttk.Label(frame, textvariable=self.metrics, wraplength=350, justify='left').grid(
            row=7, column=0, columnspan=3, sticky='w')
        ttk.Label(frame, textvariable=self.detail, wraplength=350).grid(
            row=8, column=0, columnspan=3, sticky='w', pady=(10, 0))
        frame.columnconfigure(1, weight=1)
        self.save_details = tk.BooleanVar(value=self.controller.save_details)
        self.save_details_button = ttk.Checkbutton(frame, text='保存调试数据（样张、逐帧记录）', variable=self.save_details)
        self.save_details_button.grid(row=9, column=0, columnspan=3, sticky='w', pady=(14, 0))
        ttk.Label(frame, text='默认只留最近 3 次汇总，不保存历史画面。', wraplength=350).grid(
            row=10, column=0, columnspan=3, sticky='w', pady=(6,0))
        ttk.Label(frame, text='色环模式需同时检出三个圆；按左、中、右定位，不判定环的颜色。',
                  wraplength=350).grid(row=11, column=0, columnspan=3, sticky='w', pady=(10, 0))
        viewer = ttk.Frame(root, padding=(0, 20, 20, 20))
        viewer.pack(side='right', fill='y')
        self.preview_enabled = tk.BooleanVar(value=True)
        ttk.Checkbutton(viewer, text='实时画面与坐标标注', variable=self.preview_enabled,
                        command=self.toggle_preview).pack(anchor='w', pady=(0, 10))
        self.canvas = tk.Canvas(viewer, width=640, height=480, background='#111827',
                                highlightthickness=0)
        self.canvas.pack()
        self.preview_caption = tk.StringVar(value='等待开始 · 坐标以原始图像左上角为原点')
        ttk.Label(viewer, textvariable=self.preview_caption).pack(anchor='w', pady=(8, 0))
        self._image = None
        self._preview_generation = 0
        self.preview_packet = None
        self.preview_paints = 0
        self.last_preview_age_ms = None
        self.last_preview_paint_ms = None
        self.canvas.create_text(320, 240, text='等待相机画面', fill='#cbd5e1',
                                font=('Noto Sans CJK SC', 16), tags='placeholder')
        root.after(150, self.refresh)
        root.after(33, self.refresh_preview)

    def start(self):
        try:
            self._preview_generation = 0
            self.preview_packet = None
            self.preview_caption.set('正在连接，等待画面…')
            self.canvas.delete('frame')
            self.canvas.delete('marker')
            self.metrics.set('帧率 —     往返延迟 —\n坐标 —')
            self.controller.start(self.host.get().strip(), self.source.get().strip(), MODES[self.mode.get()],
                                  preview=self.preview_enabled.get(), save_details=self.save_details.get())
        except (ValueError, RuntimeError, OSError) as exc:
            messagebox.showerror('无法开始', str(exc), parent=self.root)

    def stop(self):
        self.controller.stop()

    def open_results(self):
        if self.controller.output and self.controller.output.exists():
            subprocess.Popen(['xdg-open', str(self.controller.output)])

    def close(self):
        self.closing = True
        self.controller.stop()

    def toggle_preview(self):
        self.controller.set_preview_enabled(self.preview_enabled.get())
        self._preview_generation = 0

    def refresh_preview(self):
        if self.closing:
            return
        refresh_start = time.perf_counter()
        enabled = self.preview_enabled.get()
        if not enabled:
            self.canvas.itemconfigure('frame', state='hidden')
            self.canvas.itemconfigure('marker', state='hidden')
            self.canvas.itemconfigure('placeholder', state='normal', text='实时预览已关闭')
            self.preview_caption.set('识别和坐标回传继续运行')
        else:
            packet = self.controller.read_preview(self._preview_generation)
            if packet is not None and self.controller.active and perf_counter_ns() - packet.received_ns > 500_000_000:
                self._preview_generation = packet.generation
                self.preview_packet = None
                self.canvas.itemconfigure('frame', state='hidden')
                self.canvas.itemconfigure('marker', state='hidden')
                packet = None
            if packet is not None:
                started = time.perf_counter()
                self._preview_generation = packet.generation
                self.preview_packet = packet
                ppm = ('P6\n%d %d\n255\n' % (packet.width, packet.height)).encode('ascii') + packet.rgb
                photo = tk.PhotoImage(data=ppm, format='PPM', master=self.root)
                scale = min(640 // packet.width, 480 // packet.height)
                self._image = photo.zoom(scale, scale) if scale > 1 else photo
                self.canvas.delete('frame')
                self.canvas.delete('marker')
                self.canvas.itemconfigure('placeholder', state='hidden')
                self.canvas.create_image(0, 0, image=self._image, anchor='nw', tags='frame')
                for name, tx, ty in packet.targets:
                    x, y = tx * scale, ty * scale
                    label, color = MARKERS[name]
                    self.canvas.create_oval(x-8, y-8, x+8, y+8, outline=color, width=2, tags='marker')
                    self.canvas.create_line(x-15, y, x+15, y, fill=color, width=2, tags='marker')
                    self.canvas.create_line(x, y-15, x, y+15, fill=color, width=2, tags='marker')
                    text = '%s: (%d, %d)' % (label, tx, ty)
                    text_item = self.canvas.create_text(x, y+18, text=text, anchor='nw', fill=color,
                                                        font=('DejaVu Sans Mono', 11), tags='marker')
                    # Fit the actual rendered text, including Windows font scaling.
                    left, top, right, bottom = self.canvas.bbox(text_item)
                    pad_x, pad_y, margin = 4, 2, 4
                    dx = max(margin-left+pad_x, min(0, 640-margin-right-pad_x))
                    dy = max(margin-top+pad_y, min(0, 480-margin-bottom-pad_y))
                    self.canvas.move(text_item, dx, dy)
                    background = self.canvas.create_rectangle(
                        left+dx-pad_x, top+dy-pad_y, right+dx+pad_x, bottom+dy+pad_y,
                        fill='#111827', outline='', tags='marker')
                    self.canvas.tag_lower(background, text_item)
                if not packet.targets:
                    self.canvas.create_text(14, 20, text='未检出目标', anchor='w', fill='#ffff00',
                                            font=('Noto Sans CJK SC', 12), tags='marker')
                self.preview_paints += 1
                self.last_preview_paint_ms = (time.perf_counter() - started) * 1000
                self.last_preview_age_ms = (perf_counter_ns() - packet.received_ns) / 1e6
            if self.preview_packet is not None:
                prefix = '实时' if self.controller.active else '已停止 · 最后画面'
                if self.controller.active and perf_counter_ns() - self.preview_packet.received_ns > 1_000_000_000:
                    prefix = '画面暂未更新'
                self.preview_caption.set('%s · 原图 %d×%d · 坐标原点：左上角' % (
                    prefix, self.preview_packet.width, self.preview_packet.height))
            elif self.controller.active:
                self.canvas.itemconfigure('placeholder', state='normal', text='正在连接，等待画面…')
            else:
                self.canvas.itemconfigure('placeholder', state='normal', text='等待相机画面')
        self.root.after(max(1, 33-int((time.perf_counter()-refresh_start)*1000)), self.refresh_preview)

    def refresh(self):
        control = self.controller
        if self.closing and not control.active:
            self.root.destroy()
            return
        self.start_button.configure(state='disabled' if control.active else 'normal')
        self.stop_button.configure(state='normal' if control.active else 'disabled')
        for field in self.fields:
            field.configure(state='disabled' if control.active else 'normal')
        self.save_details_button.configure(state='disabled' if control.active else 'normal')
        self.mode_select.configure(state='disabled' if control.active else 'readonly')
        self.status.set({'idle': '等待开始', 'connecting': '正在连接', 'running': '识别运行中',
                         'stopping': '正在停止', 'error': '连接已结束'}.get(control.state, control.state))
        self.detail.set(control.message)
        if control.latest:
            row = control.latest
            detections = row['result']['detections']
            coordinates = ['%s (%d, %d)' % (TARGET_LABELS[name], x, y)
                           for name, x, y in detection_targets(detections)]
            self.metrics.set('%.1f FPS    往返 %.1f ms\n%s' %
                             (row['display_fps'], row['display_latency_ms'],
                              '\n'.join(coordinates) or '未检出目标'))
        self.root.after(150, self.refresh)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='10.184.132.1')
    parser.add_argument('--bind', default='')
    parser.add_argument('--mode', choices=list(MODES.values()), default='green')
    parser.add_argument('--start', action='store_true', help='Start after opening the window')
    args = parser.parse_args()
    root = tk.Tk()
    gui = Switch(root)
    gui.host.set(args.host)
    gui.source.set(args.bind)
    gui.mode.set(next(name for name, value in MODES.items() if value == args.mode))
    if args.start:
        root.after(300, gui.start)
    root.mainloop()


if __name__ == '__main__':
    main()
