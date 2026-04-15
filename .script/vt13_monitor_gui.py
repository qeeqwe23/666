#!/usr/bin/env python3

import threading
import tkinter as tk
from dataclasses import dataclass, field
from tkinter import ttk
from typing import List

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, Float64, UInt8, UInt16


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
class Vt13State:
    vt13_switch: int | None = None
    switch_left: int | None = None
    switch_right: int | None = None
    rotary_knob_switch: int | None = None
    joystick_left: List[float] = field(default_factory=lambda: [0.0, 0.0])
    joystick_right: List[float] = field(default_factory=lambda: [0.0, 0.0])
    mouse_velocity: List[float] = field(default_factory=lambda: [0.0, 0.0])
    mouse: int | None = None
    keyboard: int | None = None
    mouse_middle: bool = False
    pause_button: bool = False
    button_left: bool = False
    button_right: bool = False
    trigger: bool = False
    rotary_knob: float = 0.0
    mouse_wheel: float = 0.0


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


def bool_label(value: bool) -> str:
    return "ON" if value else "OFF"


class Vt13TopicBridge(Node):
    def __init__(self, state: Vt13State, lock: threading.Lock) -> None:
        super().__init__("vt13_monitor_gui")
        self.state = state
        self.lock = lock

        self.create_subscription(UInt8, "/remote/VT13switch/state", self.on_vt13_switch, 10)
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
        self.create_subscription(Float64, "/remote/mouse/mouse_wheel", self.on_mouse_wheel, 10)
        self.create_subscription(Float64, "/remote/rotary_knob", self.on_rotary_knob, 10)
        self.create_subscription(UInt8, "/remote/mouse", self.on_mouse, 10)
        self.create_subscription(UInt16, "/remote/keyboard", self.on_keyboard, 10)
        self.create_subscription(Bool, "/remote/mouse/middle", self.on_mouse_middle, 10)
        self.create_subscription(Bool, "/remote/button/pause", self.on_pause_button, 10)
        self.create_subscription(Bool, "/remote/button/left", self.on_button_left, 10)
        self.create_subscription(Bool, "/remote/button/right", self.on_button_right, 10)
        self.create_subscription(Bool, "/remote/button/trigger", self.on_trigger, 10)

    def on_vt13_switch(self, msg: UInt8) -> None:
        with self.lock:
            self.state.vt13_switch = int(msg.data)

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

    def on_mouse_wheel(self, msg: Float64) -> None:
        with self.lock:
            self.state.mouse_wheel = float(msg.data)

    def on_rotary_knob(self, msg: Float64) -> None:
        with self.lock:
            self.state.rotary_knob = float(msg.data)

    def on_mouse(self, msg: UInt8) -> None:
        with self.lock:
            self.state.mouse = int(msg.data)

    def on_keyboard(self, msg: UInt16) -> None:
        with self.lock:
            self.state.keyboard = int(msg.data)

    def on_mouse_middle(self, msg: Bool) -> None:
        with self.lock:
            self.state.mouse_middle = bool(msg.data)

    def on_pause_button(self, msg: Bool) -> None:
        with self.lock:
            self.state.pause_button = bool(msg.data)

    def on_button_left(self, msg: Bool) -> None:
        with self.lock:
            self.state.button_left = bool(msg.data)

    def on_button_right(self, msg: Bool) -> None:
        with self.lock:
            self.state.button_right = bool(msg.data)

    def on_trigger(self, msg: Bool) -> None:
        with self.lock:
            self.state.trigger = bool(msg.data)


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


class ButtonCard(ttk.Frame):
    def __init__(self, master: tk.Misc, title: str) -> None:
        super().__init__(master, padding=(12, 10))
        ttk.Label(self, text=title, style="Section.TLabel").pack(anchor="w")
        self.value_var = tk.StringVar(value="OFF")
        ttk.Label(self, textvariable=self.value_var, style="ButtonValue.TLabel").pack(
            anchor="w", pady=(8, 0)
        )

    def set_value(self, active: bool) -> None:
        self.value_var.set(bool_label(active))


class NumericCard(ttk.Frame):
    def __init__(self, master: tk.Misc, title: str) -> None:
        super().__init__(master, padding=(12, 10))
        ttk.Label(self, text=title, style="Section.TLabel").pack(anchor="w")
        self.value_var = tk.StringVar(value="0.000")
        ttk.Label(self, textvariable=self.value_var, style="StatusValue.TLabel").pack(
            anchor="w", pady=(8, 0)
        )

    def set_value(self, value: float) -> None:
        self.value_var.set(f"{value: .3f}")


class Vt13MonitorApp:
    def __init__(self) -> None:
        self.root = tk.Tk()
        self.root.title("RMCS VT13 Monitor")
        self.root.geometry("1080x820")
        self.root.configure(bg="#efe7da")

        self.state = Vt13State()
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
        style.configure(
            "Title.TLabel", background="#efe7da", foreground="#1b1815", font=("Helvetica", 20, "bold")
        )
        style.configure(
            "Hint.TLabel", background="#efe7da", foreground="#6c6258", font=("Helvetica", 10)
        )
        style.configure(
            "Section.TLabel", background="#fffaf1", foreground="#5b5148", font=("Helvetica", 11, "bold")
        )
        style.configure(
            "StatusValue.TLabel", background="#fffaf1", foreground="#1b1815", font=("Helvetica", 17, "bold")
        )
        style.configure(
            "ButtonValue.TLabel", background="#fffaf1", foreground="#395a2c", font=("Helvetica", 16, "bold")
        )
        style.configure(
            "KeyOn.TLabel",
            background="#c9e7b6",
            foreground="#21361b",
            font=("Helvetica", 10, "bold"),
            padding=(8, 5),
        )
        style.configure(
            "KeyOff.TLabel",
            background="#ddd4c6",
            foreground="#766b61",
            font=("Helvetica", 10),
            padding=(8, 5),
        )

    def _build_layout(self) -> None:
        outer = ttk.Frame(self.root, padding=18)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.columnconfigure(1, weight=1)
        outer.rowconfigure(2, weight=1)
        outer.rowconfigure(3, weight=1)

        ttk.Label(outer, text="RMCS VT13 Monitor", style="Title.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Label(
            outer,
            text="显示 VT13 单拨档、专属按键、摇杆、鼠标和键盘状态。先启动 RMCS 主程序，再打开这个面板。",
            style="Hint.TLabel",
        ).grid(row=1, column=0, columnspan=2, sticky="w", pady=(4, 16))

        switch_row = ttk.Frame(outer)
        switch_row.grid(row=2, column=0, sticky="nsew", padx=(0, 10))
        for column in range(2):
            switch_row.columnconfigure(column, weight=1)

        self.vt13_switch_card = StatusCard(switch_row, "VT13 Switch")
        self.vt13_switch_card.configure(style="Card.TFrame")
        self.vt13_switch_card.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

        self.rotary_switch_card = StatusCard(switch_row, "Rotary Switch")
        self.rotary_switch_card.configure(style="Card.TFrame")
        self.rotary_switch_card.grid(row=0, column=1, sticky="nsew", padx=(8, 0))

        self.left_switch_card = StatusCard(switch_row, "Legacy Left Switch")
        self.left_switch_card.configure(style="Card.TFrame")
        self.left_switch_card.grid(row=1, column=0, sticky="nsew", padx=(0, 8), pady=(12, 0))

        self.right_switch_card = StatusCard(switch_row, "Legacy Right Switch")
        self.right_switch_card.configure(style="Card.TFrame")
        self.right_switch_card.grid(row=1, column=1, sticky="nsew", padx=(8, 0), pady=(12, 0))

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

        detail_row = ttk.Frame(outer)
        detail_row.grid(row=3, column=0, columnspan=2, sticky="nsew", pady=(14, 0))
        detail_row.columnconfigure(0, weight=1)
        detail_row.columnconfigure(1, weight=1)
        detail_row.columnconfigure(2, weight=2)

        button_card = ttk.Frame(detail_row, style="Card.TFrame", padding=(12, 10))
        button_card.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        button_card.columnconfigure((0, 1), weight=1)
        ttk.Label(button_card, text="VT13 Buttons", style="Section.TLabel").grid(
            row=0, column=0, columnspan=2, sticky="w"
        )

        self.pause_button_card = ButtonCard(button_card, "Pause")
        self.pause_button_card.grid(row=1, column=0, sticky="ew", padx=(0, 6), pady=(8, 0))
        self.left_button_card = ButtonCard(button_card, "Left")
        self.left_button_card.grid(row=1, column=1, sticky="ew", padx=(6, 0), pady=(8, 0))
        self.right_button_card = ButtonCard(button_card, "Right")
        self.right_button_card.grid(row=2, column=0, sticky="ew", padx=(0, 6), pady=(8, 0))
        self.trigger_button_card = ButtonCard(button_card, "Trigger")
        self.trigger_button_card.grid(row=2, column=1, sticky="ew", padx=(6, 0), pady=(8, 0))

        mouse_card = ttk.Frame(detail_row, style="Card.TFrame", padding=(12, 10))
        mouse_card.grid(row=0, column=1, sticky="nsew", padx=(0, 10))
        mouse_card.columnconfigure((0, 1), weight=1)
        ttk.Label(mouse_card, text="Mouse", style="Section.TLabel").grid(
            row=0, column=0, columnspan=2, sticky="w"
        )
        self.mouse_left_card = ButtonCard(mouse_card, "Left")
        self.mouse_left_card.grid(row=1, column=0, sticky="ew", padx=(0, 6), pady=(8, 0))
        self.mouse_right_card = ButtonCard(mouse_card, "Right")
        self.mouse_right_card.grid(row=1, column=1, sticky="ew", padx=(6, 0), pady=(8, 0))
        self.mouse_middle_card = ButtonCard(mouse_card, "Middle")
        self.mouse_middle_card.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(8, 0))

        misc_card = ttk.Frame(detail_row, style="Card.TFrame", padding=(12, 10))
        misc_card.grid(row=0, column=2, sticky="nsew")
        misc_card.columnconfigure((0, 1), weight=1)
        ttk.Label(misc_card, text="Analog Extras", style="Section.TLabel").grid(
            row=0, column=0, columnspan=2, sticky="w"
        )
        self.rotary_knob_card = NumericCard(misc_card, "Rotary Knob")
        self.rotary_knob_card.grid(row=1, column=0, sticky="ew", padx=(0, 6), pady=(8, 0))
        self.mouse_wheel_card = NumericCard(misc_card, "Mouse Wheel")
        self.mouse_wheel_card.grid(row=1, column=1, sticky="ew", padx=(6, 0), pady=(8, 0))

        keyboard_card = ttk.Frame(outer, style="Card.TFrame", padding=(12, 10))
        keyboard_card.grid(row=4, column=0, columnspan=2, sticky="nsew", pady=(14, 0))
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

    def _shutdown_ros(self) -> None:
        try:
            ros_node = getattr(self, "ros_node", None)
            if ros_node is not None:
                ros_node.destroy_node()
                self.ros_node = None
        except Exception:
            pass

        try:
            rclpy.shutdown()
        except RuntimeError:
            # Another thread may have already shut down the global ROS context.
            pass
        except Exception:
            pass

    def _ros_spin(self) -> None:
        rclpy.init()
        self.ros_node = Vt13TopicBridge(self.state, self.lock)
        try:
            rclpy.spin(self.ros_node)
        finally:
            self._shutdown_ros()

    def refresh(self) -> None:
        with self.lock:
            state = Vt13State(
                vt13_switch=self.state.vt13_switch,
                switch_left=self.state.switch_left,
                switch_right=self.state.switch_right,
                rotary_knob_switch=self.state.rotary_knob_switch,
                joystick_left=list(self.state.joystick_left),
                joystick_right=list(self.state.joystick_right),
                mouse_velocity=list(self.state.mouse_velocity),
                mouse=self.state.mouse,
                keyboard=self.state.keyboard,
                mouse_middle=self.state.mouse_middle,
                pause_button=self.state.pause_button,
                button_left=self.state.button_left,
                button_right=self.state.button_right,
                trigger=self.state.trigger,
                rotary_knob=self.state.rotary_knob,
                mouse_wheel=self.state.mouse_wheel,
            )

        self.vt13_switch_card.set_value(switch_label(state.vt13_switch))
        self.rotary_switch_card.set_value(switch_label(state.rotary_knob_switch))
        self.left_switch_card.set_value(switch_label(state.switch_left))
        self.right_switch_card.set_value(switch_label(state.switch_right))

        self.left_joystick.update_values(state.joystick_left, color="#ba5a31")
        self.right_joystick.update_values(state.joystick_right, color="#1f6aa5")
        self.mouse_velocity.update_values(state.mouse_velocity, color="#4a8b57")

        mouse_left, mouse_right = mouse_state(state.mouse)
        self.mouse_left_card.set_value(mouse_left)
        self.mouse_right_card.set_value(mouse_right)
        self.mouse_middle_card.set_value(state.mouse_middle)

        self.pause_button_card.set_value(state.pause_button)
        self.left_button_card.set_value(state.button_left)
        self.right_button_card.set_value(state.button_right)
        self.trigger_button_card.set_value(state.trigger)

        self.rotary_knob_card.set_value(state.rotary_knob)
        self.mouse_wheel_card.set_value(state.mouse_wheel)

        for index, label in enumerate(self.key_labels):
            label.configure(
                style="KeyOn.TLabel" if keyboard_state(state.keyboard, index) else "KeyOff.TLabel"
            )

        self.root.after(50, self.refresh)

    def on_close(self) -> None:
        self._shutdown_ros()
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    app = Vt13MonitorApp()
    app.run()


if __name__ == "__main__":
    main()
