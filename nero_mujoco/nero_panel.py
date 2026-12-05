"""Desktop joint controls for the MuJoCo viewer."""

import math
import tkinter as tk
from contextlib import nullcontext
from queue import Empty, Queue
from threading import Event, Thread
from tkinter import ttk

from nero_control import ARM_JOINTS
from nero_drive import COMMAND_RATE, MAX_COMMAND_RATE, JointDrive, connected_drive
from nero_feedback import Feedback


BACKGROUND = "#111a24"
SURFACE = "#1c2936"
TEXT = "#e9eff5"
MUTED = "#a4b4c4"
ACCENT = "#80ddd0"
FONT = "Noto Sans CJK SC"
MIN_STEP = 1.0
MAX_STEP = 20.0
MIN_SPEED = round(math.degrees(COMMAND_RATE))
MAX_SPEED = round(math.degrees(MAX_COMMAND_RATE))


class PreviewTransport:
    """Local simulated feedback. No ROS node or CAN socket is created."""

    def __init__(self, arm):
        self.sample = Feedback(tuple(arm.get_arm_angles().values()), arm.get_positions()["gripper"])
        self.gate_open = False

    def poll(self, timeout=0):
        return self.sample

    def check_status(self, *, timeout=0):
        pass

    def check_driver(self):
        pass

    def set_gate(self, enabled):
        self.gate_open = enabled

    def publish(self, positions):
        if not self.gate_open:
            raise RuntimeError("Simulation control gate is closed")
        self.sample = Feedback(tuple(positions), self.sample.opening)


class JointPanel:
    def __init__(self, root, arm, viewer, channel, preview):
        self.root, self.viewer, self.preview = root, viewer, preview
        self.commands, self.events = Queue(), Queue()
        self.stop = Event()
        self.current, self.origins = {}, {}
        self.ready, self.busy, self.armed = False, False, preview
        self.selected = {name: tk.BooleanVar(root, name == "joint6") for name in ARM_JOINTS}
        self.step = tk.StringVar(root, "1.00")
        self.speed = tk.IntVar(root, MIN_SPEED)
        self.speed_text = tk.StringVar(root, f"{MIN_SPEED}°/秒")
        self.speed.trace_add("write", lambda *_: self.speed_text.set(f"{self.speed.get()}°/秒"))
        self.connection = tk.StringVar(root, "正在读取关节反馈")
        self.notice = tk.StringVar(root, "")
        self.selection_text = tk.StringVar(root)
        self.values = {name: tk.StringVar(root, "—") for name in ARM_JOINTS}
        self.origin_values = {name: tk.StringVar(root, "—") for name in ARM_JOINTS}
        self.motion_buttons = {}
        self.group_buttons = {}
        self.build()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.worker = Thread(target=self.run_drive, args=(arm, channel), name="nero-panel-drive")
        self.worker.start()
        root.after(60, self.refresh)

    def build(self):
        root = self.root
        root.title("NERO 关节控制 · 模拟预览" if self.preview else "NERO 关节控制 · 真机")
        root.configure(background=BACKGROUND)
        root.geometry("+30+130")
        root.resizable(False, False)

        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background=BACKGROUND)
        style.configure("TLabel", background=BACKGROUND, foreground=TEXT, font=(FONT, 10))
        style.configure("Title.TLabel", foreground=TEXT, font=(FONT, 17, "bold"))
        style.configure("Muted.TLabel", foreground=MUTED, font=(FONT, 9))
        style.configure("Status.TLabel", foreground=ACCENT, font=(FONT, 9))
        style.configure("Value.TLabel", foreground=TEXT, font=("DejaVu Sans Mono", 11))
        style.configure("TButton", font=(FONT, 10), background=SURFACE, foreground=TEXT,
                        borderwidth=1, padding=(9, 5))
        style.map("TButton", background=[("active", "#314758"), ("disabled", "#1a242e")],
                  foreground=[("disabled", "#708092")])
        style.configure("TCheckbutton", background=BACKGROUND, foreground=TEXT, font=(FONT, 10))
        style.map("TCheckbutton", foreground=[("selected", ACCENT)], background=[("active", BACKGROUND)])
        style.configure("TCombobox", font=(FONT, 10), padding=(5, 3))

        body = ttk.Frame(root, padding=(17, 14))
        body.grid(sticky="nsew")
        header = ttk.Frame(body)
        header.grid(row=0, column=0, sticky="ew")
        ttk.Label(header, text="NERO 关节控制", style="Title.TLabel").pack(side="left")
        mode = "模拟预览" if self.preview else "真机"
        ttk.Label(header, text=mode, style="Status.TLabel").pack(side="right", padx=(15, 0))
        ttk.Label(body, textvariable=self.connection, style="Muted.TLabel").grid(row=1, sticky="w", pady=(4, 12))

        steps = ttk.Frame(body)
        steps.grid(row=2, sticky="ew", pady=(0, 9))
        ttk.Label(steps, text=f"单次步长  {MIN_STEP:g}–{MAX_STEP:g}°").pack(side="left")
        self.step_input = ttk.Combobox(steps, textvariable=self.step, width=8,
                                       values=("1.00", "2.00", "5.00", "10.00", "20.00"))
        self.step_input.pack(side="right")
        speed = ttk.Frame(body)
        speed.grid(row=3, sticky="ew", pady=(0, 9))
        speed.grid_columnconfigure(0, weight=1)
        ttk.Label(speed, text=f"点动速度  {MIN_SPEED}–{MAX_SPEED}°/秒").grid(row=0, column=0, sticky="w")
        ttk.Label(speed, textvariable=self.speed_text, style="Status.TLabel").grid(row=0, column=1, sticky="e")
        self.speed_slider = tk.Scale(
            speed, variable=self.speed, from_=MIN_SPEED, to=MAX_SPEED, resolution=1,
            orient=tk.HORIZONTAL, showvalue=False, sliderlength=25,
            background=BACKGROUND, activebackground=ACCENT, troughcolor=SURFACE,
            highlightthickness=0, borderwidth=0,
        )
        self.speed_slider.grid(row=1, column=0, columnspan=2, sticky="ew")

        table = ttk.Frame(body)
        table.grid(row=4, sticky="ew")
        table.grid_columnconfigure(1, weight=1)
        ttk.Label(table, text="关节", style="Muted.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(table, text="当前角度", style="Muted.TLabel").grid(row=0, column=1, sticky="e", padx=(8, 10))
        ttk.Label(table, text="已存起点", style="Muted.TLabel").grid(row=0, column=2, sticky="e", padx=(6, 12))
        ttk.Label(table, text="单轴点动", style="Muted.TLabel").grid(row=0, column=3, columnspan=2)
        for index, joint in enumerate(ARM_JOINTS, start=1):
            ttk.Checkbutton(table, text=f"J{index}", variable=self.selected[joint],
                            command=self.update_buttons).grid(row=index, column=0, sticky="w")
            ttk.Label(table, textvariable=self.values[joint], style="Value.TLabel",
                      anchor="e", width=10).grid(row=index, column=1, sticky="e", padx=(8, 10))
            ttk.Label(table, textvariable=self.origin_values[joint], style="Value.TLabel",
                      anchor="e", width=10).grid(row=index, column=2, sticky="e", padx=(6, 12))
            for column, direction, label in ((3, -1, "−"), (4, 1, "+")):
                button = ttk.Button(table, text=label, width=3,
                                    command=lambda name=joint, sign=direction: self.jog((name,), sign))
                button.grid(row=index, column=column, padx=(0, 4), pady=2)
                self.motion_buttons[joint, direction] = button

        ttk.Label(body, textvariable=self.selection_text).grid(row=5, sticky="w", pady=(10, 4))
        group = ttk.Frame(body)
        group.grid(row=6, sticky="ew")
        for direction, label in ((-1, "选中轴 −"), (1, "选中轴 +")):
            button = ttk.Button(group, text=label,
                                command=lambda sign=direction: self.jog(self.selected_joints(), sign))
            button.pack(side="left", fill="x", expand=True, padx=(0, 4))
            self.group_buttons[direction] = button
        actions = ttk.Frame(body)
        actions.grid(row=7, sticky="ew", pady=(5, 0))
        self.save_button = ttk.Button(actions, text="保存起点", command=self.save_origin)
        self.save_button.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.return_button = ttk.Button(actions, text="返回起点", command=self.go_back)
        self.return_button.pack(side="left", fill="x", expand=True, padx=(0, 4))

        if not self.preview:
            self.arm_button = ttk.Button(body, text="开启真机点动", command=self.toggle_armed)
            self.arm_button.grid(row=8, sticky="ew", pady=(10, 0))
        ttk.Label(body, textvariable=self.notice, style="Status.TLabel", wraplength=390,
                  justify="left").grid(row=9, sticky="w", pady=(8, 0))
        self.update_buttons()

    def selected_joints(self):
        return tuple(name for name in ARM_JOINTS if self.selected[name].get())

    @staticmethod
    def joint_labels(joints):
        return "、".join(f"J{name[-1]}" for name in joints)

    def update_buttons(self):
        can_move = self.ready and self.armed and not self.busy
        self.speed_slider.configure(state="disabled" if self.busy else "normal")
        joints = self.selected_joints()
        self.selection_text.set("已选 " + self.joint_labels(joints) if joints else "勾选需要一起移动的关节")
        for button in self.motion_buttons.values():
            button.configure(state="normal" if can_move else "disabled")
        for button in (*self.group_buttons.values(), self.return_button):
            button.configure(state="normal" if can_move and joints else "disabled")
        self.save_button.configure(state="normal" if self.ready and not self.busy and joints else "disabled")
        if not self.preview:
            self.arm_button.configure(state="normal" if self.ready and not self.busy else "disabled",
                                      text="锁定真机点动" if self.armed else "开启真机点动")

    def save_origin(self):
        joints = self.selected_joints()
        if self.ready and not self.busy and joints:
            for name in joints:
                self.origins[name] = self.current[name]
                self.origin_values[name].set(f"{math.degrees(self.origins[name]):+.3f}°")
            self.notice.set(f"已保存 {self.joint_labels(joints)} 起点")

    def toggle_armed(self):
        if self.ready and not self.busy:
            self.armed = not self.armed
            self.notice.set("真机点动已开启" if self.armed else "真机点动已锁定")
            self.update_buttons()

    def request(self, action, targets):
        if self.ready and self.armed and not self.busy and targets:
            self.busy = True
            self.notice.set(f"{self.joint_labels(targets)} 正在执行")
            self.commands.put((action, targets, math.radians(self.speed.get())))
            self.update_buttons()

    def jog(self, joints, sign):
        try:
            step = float(self.step.get())
        except ValueError:
            step = math.nan
        if not MIN_STEP <= step <= MAX_STEP:
            self.notice.set(f"请输入 {MIN_STEP:g} 到 {MAX_STEP:g} 度之间的步长")
            self.step_input.focus_set()
            self.step_input.selection_range(0, tk.END)
            return
        self.request("jog", {name: sign * step for name in joints})

    def go_back(self):
        self.request("position", {name: self.origins[name] for name in self.selected_joints()})

    def run_drive(self, arm, channel):
        max_move = math.radians(MAX_STEP)
        if self.preview:
            transport = PreviewTransport(arm)
            session = nullcontext(
                JointDrive(arm, self.viewer, transport, transport, arm.get_limits(), max_move=max_move)
            )
        else:
            session = connected_drive(arm, self.viewer, channel, max_move=max_move)
        try:
            with session as drive:
                self.viewer.set_texts((None, None, "PANEL | Simulation" if self.preview else "PANEL | Live", None))
                while not self.stop.is_set() and self.viewer.is_running():
                    try:
                        action, targets, rate = self.commands.get(timeout=0.14)
                    except Empty:
                        try:
                            positions = drive.align()
                        except (RuntimeError, OSError) as error:
                            self.events.put(("unavailable", str(error)))
                            continue
                        try:
                            drive.output.check_status(timeout=0.1)
                            drive.output.check_driver()
                        except RuntimeError as error:
                            self.events.put(("pose", (positions, str(error))))
                        else:
                            self.events.put(("pose", (positions, "")))
                        continue
                    if self.stop.is_set():
                        break
                    try:
                        if action == "jog":
                            positions = drive.jog_joints(targets, rate=rate)
                        else:
                            positions = drive.set_positions(targets, rate=rate)
                    except (RuntimeError, ValueError, OSError) as error:
                        self.events.put(("rejected", str(error)))
                    else:
                        self.events.put(("pose", (positions, "")))
                        self.events.put(("done", f"{self.joint_labels(targets)} 已到位"))
        except InterruptedError:
            pass
        except Exception as error:
            self.events.put(("offline", str(error)))

    def refresh(self):
        if not self.viewer.is_running():
            self.close()
            return
        while not self.events.empty():
            event, data = self.events.get_nowait()
            if event == "pose":
                positions, control_error = data
                self.ready = not control_error
                self.current = positions
                if not self.origins:
                    self.origins = positions.copy()
                    for name, position in self.origins.items():
                        self.origin_values[name].set(f"{math.degrees(position):+.3f}°")
                if control_error:
                    if not self.preview:
                        self.armed = False
                    self.connection.set("CAN 反馈在线 · 等待 ROS 2 控制接口")
                    self.notice.set(control_error)
                else:
                    if self.connection.get() == "CAN 反馈在线 · 等待 ROS 2 控制接口":
                        self.notice.set("")
                    self.connection.set("模拟关节反馈" if self.preview else "真机关节反馈在线")
                for name, position in positions.items():
                    self.values[name].set(f"{math.degrees(position):+.3f}°")
            elif event in ("unavailable", "offline"):
                self.ready = self.busy = False
                if not self.preview:
                    self.armed = False
                self.connection.set("等待关节反馈" if event == "unavailable" else "控制面板连接失败")
                self.notice.set(data)
            else:
                self.busy = False
                self.notice.set(data)
        self.update_buttons()
        self.root.after(60, self.refresh)

    def close(self):
        self.stop.set()
        self.viewer.close()
        self.root.quit()


def run_panel(arm, viewer, channel, preview=False):
    root = tk.Tk()
    panel = JointPanel(root, arm, viewer, channel, preview)
    try:
        root.mainloop()
    finally:
        panel.close()
        panel.worker.join()
        root.destroy()
