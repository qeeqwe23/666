#!/usr/bin/env python3

import threading
import tkinter as tk
from dataclasses import dataclass, field
from tkinter import ttk
from typing import List

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt8, UInt16


SWITCH_NAMES = {
    0: "UNKNOWN",
    1: "UP",
    2: "DOWN",
    3: "MIDDLE",
}

KEYBOARD_BITS = [
    "W",
    "S",
    "A",
    "D",
    "Shift",
    "Ctrl",
    "Q",
    "E",
    "R",
    "F",
    "G",
    "Z",
    "X",
    "C",
    "V",
    "B",
]


@dataclass
class RemoteState:
    switch_left: int | None = None
    switch_right: int | None = None
    rotary_knob_switch: int | None = None
    joystick_left: List[float] = field(default_factory=lambda: [0.0, 0.0])
    joystick_right: List[float] = field(default_factory=lambda: [0.0, 0.0])
    mouse_velocity: List[float] = field(default_factory=lambda: [0.0, 0.0])
    mouse: int | None = None
    keyboard: int | None = None


def clamp_unit(value: float) -> float:
    return max(-1.0, min(1.0, value))


def switch_label(value: int | None) -> str:
    if value is None:
        return "--"
    return SWITCH_NAMES.get(value, f"INVALID({value})")


def mouse_state(value: int | None) -> tuple[bool, bool]:
    if value is None:
        return False, False
    return bool(value & 0b01), bool(value & 0b10)


def keyboard_state(value: int | None, index: int) -> bool:
    if value is None:
        return False
    return bool(value & (1 << index))


class RemoteTopicBridge(Node):
    def __init__(self, state: RemoteState, lock: threading.Lock) -> None:
        super().__init__("remote_monitor_gui")
        self.state = state
        self.lock = lock

        self.create_subscription(UInt8, "/remote/switch/left", self.on_switch_left, 10)
        self.create_subscription(UInt8, "/remote/switch/right", self.on_switch_right, 10)
        self.create_subscription(
            UInt8, "/remote/rotary_knob_switch", self.on_rotary_knob_switch, 10
        )
        self.create_subscription(
            Float32MultiArray, "/remote/joystick/left", self.on_joystick_left, 10
        )
        self.create_subscription(
            Float32MultiArray, "/remote/joystick/right", self.on_joystick_right, 10
        )
        self.create_subscription(
            Float32MultiArray, "/remote/mouse/velocity", self.on_mouse_velocity, 10
        )
        self.create_subscription(UInt8, "/remote/mouse", self.on_mouse, 10)
        self.create_subscription(UInt16, "/remote/keyboard", self.on_keyboard, 10)

    def on_switch_left(self, msg: UInt8) -> None:
        with self.lock:
            self.state.switch_left = int(msg.data)

    def on_switch_right(self, msg: UInt8) -> None:
        with self.lock:
            self.state.switch_right = int(msg.data)

    def on_rotary_knob_switch(self, msg: UInt8) -> None:
        with self.lock:
            self.state.rotary_knob_switch = int(msg.data)

    def on_joystick_left(self, msg: Float32MultiArray) -> None:
        with self.lock:
            self.state.joystick_left = list(msg.data[:2]) if len(msg.data) >= 2 else [0.0, 0.0]

    def on_joystick_right(self, msg: Float32MultiArray) -> None:
        with self.lock:
            self.state.joystick_right = list(msg.data[:2]) if len(msg.data) >= 2 else [0.0, 0.0]

    def on_mouse_velocity(self, msg: Float32MultiArray) -> None:
        with self.lock:
            self.state.mouse_velocity = list(msg.data[:2]) if len(msg.data) >= 2 else [0.0, 0.0]

    def on_mouse(self, msg: UInt8) -> None:
        with self.lock:
            self.state.mouse = int(msg.data)

    def on_keyboard(self, msg: UInt16) -> None:
        with self.lock:
            self.state.keyboard = int(msg.data)


class Vec2Bar(ttk.Frame):
    def __init__(self, master: tk.Misc, title: str) -> None:
        super().__init__(master, padding=(10, 8))
        self.columnconfigure(1, weight=1)

        ttk.Label(self, text=title, style="Section.TLabel").grid(
            row=0, column=0, columnspan=2, sticky="w"
        )

        self.x_var = tk.StringVar(value="x: 0.000")
        self.y_var = tk.StringVar(value="y: 0.000")

        ttk.Label(self, textvariable=self.x_var).grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.x_canvas = tk.Canvas(self, width=220, height=18, highlightthickness=0, bg="#f3efe6")
        self.x_canvas.grid(row=1, column=1, sticky="ew", padx=(10, 0), pady=(6, 0))

        ttk.Label(self, textvariable=self.y_var).grid(row=2, column=0, sticky="w", pady=(6, 0))
        self.y_canvas = tk.Canvas(self, width=220, height=18, highlightthickness=0, bg="#f3efe6")
        self.y_canvas.grid(row=2, column=1, sticky="ew", padx=(10, 0), pady=(6, 0))

        self._init_bar(self.x_canvas)
        self._init_bar(self.y_canvas)

    @staticmethod
    def _init_bar(canvas: tk.Canvas) -> None:
        canvas.create_rectangle(4, 4, 216, 14, fill="#e0d8ca", outline="")
        canvas.create_line(110, 2, 110, 16, fill="#705f52", width=2)
        canvas.create_rectangle(108, 3, 112, 15, fill="#1f6aa5", outline="", tags="fill")

    def _set_value(self, canvas: tk.Canvas, value: float, color: str) -> None:
        value = clamp_unit(value)
        center = 110
        width = 106 * abs(value)
        if value >= 0:
            x1, x2 = center, center + width
        else:
            x1, x2 = center - width, center
        canvas.coords("fill", x1, 3, x2, 15)
        canvas.itemconfig("fill", fill=color)

    def update_values(self, vec: List[float], color: str = "#1f6aa5") -> None:
        x = vec[0] if len(vec) >= 1 else 0.0
        y = vec[1] if len(vec) >= 2 else 0.0
        self.x_var.set(f"x: {x: .3f}")
        self.y_var.set(f"y: {y: .3f}")
        self._set_value(self.x_canvas, x, color)
        self._set_value(self.y_canvas, y, color)


class StatusCard(ttk.Frame):
    def __init__(self, master: tk.Misc, title: str) -> None:
        super().__init__(master, padding=(12, 10))
        ttk.Label(self, text=title, style="Section.TLabel").pack(anchor="w")
        self.value_var = tk.StringVar(value="--")
        ttk.Label(self, textvariable=self.value_var, style="StatusValue.TLabel").pack(
            anchor="w", pady=(8, 0)
        )

    def set_value(self, value: str) -> None:
        self.value_var.set(value)


class RemoteMonitorApp:
    def __init__(self) -> None:
        self.root = tk.Tk()
        self.root.title("RMCS Remote Monitor")
        self.root.geometry("880x620")
        self.root.configure(bg="#efe7da")

        self.state = RemoteState()
        self.lock = threading.Lock()

        self._setup_style()
        self._build_layout()
        self._start_ros_thread()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self.refresh)

    def _setup_style(self) -> None:
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TFrame", background="#efe7da")
        style.configure("Card.TFrame", background="#fffaf1", relief="flat")
        style.configure("Title.TLabel", background="#efe7da", foreground="#1b1815", font=("Helvetica", 20, "bold"))
        style.configure("Hint.TLabel", background="#efe7da", foreground="#6c6258", font=("Helvetica", 10))
        style.configure("Section.TLabel", background="#fffaf1", foreground="#5b5148", font=("Helvetica", 11, "bold"))
        style.configure("StatusValue.TLabel", background="#fffaf1", foreground="#1b1815", font=("Helvetica", 17, "bold"))
        style.configure("KeyOn.TLabel", background="#c9e7b6", foreground="#21361b", font=("Helvetica", 10, "bold"), padding=(8, 5))
        style.configure("KeyOff.TLabel", background="#ddd4c6", foreground="#766b61", font=("Helvetica", 10), padding=(8, 5))

    def _build_layout(self) -> None:
        outer = ttk.Frame(self.root, padding=18)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.columnconfigure(1, weight=1)
        outer.rowconfigure(2, weight=1)

        ttk.Label(outer, text="RMCS Remote Monitor", style="Title.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Label(
            outer,
            text="实时显示拨杆、摇杆、鼠标和键盘状态。先启动 RMCS 主程序，再打开这个面板。",
            style="Hint.TLabel",
        ).grid(row=1, column=0, columnspan=2, sticky="w", pady=(4, 16))

        switch_row = ttk.Frame(outer)
        switch_row.grid(row=2, column=0, sticky="nsew", padx=(0, 10))
        switch_row.columnconfigure((0, 1), weight=1)

        self.left_switch_card = StatusCard(switch_row, "Left Switch")
        self.left_switch_card.configure(style="Card.TFrame")
        self.left_switch_card.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

        self.right_switch_card = StatusCard(switch_row, "Right Switch")
        self.right_switch_card.configure(style="Card.TFrame")
        self.right_switch_card.grid(row=0, column=1, sticky="nsew", padx=(8, 0))

        self.rotary_switch_card = StatusCard(switch_row, "Rotary Switch")
        self.rotary_switch_card.configure(style="Card.TFrame")
        self.rotary_switch_card.grid(row=1, column=0, columnspan=2, sticky="nsew", pady=(12, 0))

        analog_col = ttk.Frame(outer)
        analog_col.grid(row=2, column=1, sticky="nsew")
        analog_col.columnconfigure(0, weight=1)

        self.left_joystick = Vec2Bar(analog_col, "Joystick Left")
        self.left_joystick.configure(style="Card.TFrame")
        self.left_joystick.grid(row=0, column=0, sticky="ew")

        self.right_joystick = Vec2Bar(analog_col, "Joystick Right")
        self.right_joystick.configure(style="Card.TFrame")
        self.right_joystick.grid(row=1, column=0, sticky="ew", pady=(12, 0))

        self.mouse_velocity = Vec2Bar(analog_col, "Mouse Velocity")
        self.mouse_velocity.configure(style="Card.TFrame")
        self.mouse_velocity.grid(row=2, column=0, sticky="ew", pady=(12, 0))

        bottom = ttk.Frame(outer)
        bottom.grid(row=3, column=0, columnspan=2, sticky="nsew", pady=(14, 0))
        bottom.columnconfigure(0, weight=1)
        bottom.columnconfigure(1, weight=2)

        mouse_card = ttk.Frame(bottom, style="Card.TFrame", padding=(12, 10))
        mouse_card.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        ttk.Label(mouse_card, text="Mouse Buttons", style="Section.TLabel").pack(anchor="w")
        self.mouse_left_var = tk.StringVar(value="Left: 0")
        self.mouse_right_var = tk.StringVar(value="Right: 0")
        ttk.Label(mouse_card, textvariable=self.mouse_left_var, style="StatusValue.TLabel").pack(
            anchor="w", pady=(8, 0)
        )
        ttk.Label(mouse_card, textvariable=self.mouse_right_var, style="StatusValue.TLabel").pack(
            anchor="w", pady=(4, 0)
        )

        keyboard_card = ttk.Frame(bottom, style="Card.TFrame", padding=(12, 10))
        keyboard_card.grid(row=0, column=1, sticky="nsew")
        ttk.Label(keyboard_card, text="Keyboard", style="Section.TLabel").grid(
            row=0, column=0, columnspan=4, sticky="w"
        )

        self.key_labels: list[ttk.Label] = []
        for index, key in enumerate(KEYBOARD_BITS):
            label = ttk.Label(keyboard_card, text=key, style="KeyOff.TLabel")
            label.grid(row=1 + index // 4, column=index % 4, sticky="ew", padx=4, pady=4)
            self.key_labels.append(label)

    def _start_ros_thread(self) -> None:
        self.ros_thread = threading.Thread(target=self._ros_spin, daemon=True)
        self.ros_thread.start()

    def _ros_spin(self) -> None:
        rclpy.init()
        self.ros_node = RemoteTopicBridge(self.state, self.lock)
        try:
            rclpy.spin(self.ros_node)
        finally:
            if hasattr(self, "ros_node"):
                self.ros_node.destroy_node()
            rclpy.shutdown()

    def refresh(self) -> None:
        with self.lock:
            state = RemoteState(
                switch_left=self.state.switch_left,
                switch_right=self.state.switch_right,
                rotary_knob_switch=self.state.rotary_knob_switch,
                joystick_left=list(self.state.joystick_left),
                joystick_right=list(self.state.joystick_right),
                mouse_velocity=list(self.state.mouse_velocity),
                mouse=self.state.mouse,
                keyboard=self.state.keyboard,
            )

        self.left_switch_card.set_value(switch_label(state.switch_left))
        self.right_switch_card.set_value(switch_label(state.switch_right))
        self.rotary_switch_card.set_value(switch_label(state.rotary_knob_switch))

        self.left_joystick.update_values(state.joystick_left, color="#ba5a31")
        self.right_joystick.update_values(state.joystick_right, color="#1f6aa5")
        self.mouse_velocity.update_values(state.mouse_velocity, color="#4a8b57")

        mouse_left, mouse_right = mouse_state(state.mouse)
        self.mouse_left_var.set(f"Left: {int(mouse_left)}")
        self.mouse_right_var.set(f"Right: {int(mouse_right)}")

        for index, label in enumerate(self.key_labels):
            label.configure(style="KeyOn.TLabel" if keyboard_state(state.keyboard, index) else "KeyOff.TLabel")

        self.root.after(50, self.refresh)

    def on_close(self) -> None:
        try:
            if hasattr(self, "ros_node"):
                self.ros_node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    app = RemoteMonitorApp()
    app.run()


if __name__ == "__main__":
    main()
