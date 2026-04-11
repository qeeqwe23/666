#!/usr/bin/env python3

import argparse
from dataclasses import dataclass, field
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
    "w",
    "s",
    "a",
    "d",
    "shift",
    "ctrl",
    "q",
    "e",
    "r",
    "f",
    "g",
    "z",
    "x",
    "c",
    "v",
    "b",
]


def format_switch(value: int | None) -> str:
    if value is None:
        return "--"
    return f"{value} ({SWITCH_NAMES.get(value, 'INVALID')})"


def format_vec2(value: List[float] | None) -> str:
    if not value or len(value) < 2:
        return "[--, --]"
    return f"[{value[0]: .3f}, {value[1]: .3f}]"


def format_mouse_bits(value: int | None) -> str:
    if value is None:
        return "--"
    left = bool(value & 0b01)
    right = bool(value & 0b10)
    return f"left={int(left)} right={int(right)} raw=0x{value:02x}"


def format_keyboard_bits(value: int | None) -> str:
    if value is None:
        return "--"
    active = [name for index, name in enumerate(KEYBOARD_BITS) if value & (1 << index)]
    keys = ",".join(active) if active else "none"
    return f"{keys} (0x{value:04x})"


@dataclass
class RemoteState:
    switch_left: int | None = None
    switch_right: int | None = None
    rotary_knob_switch: int | None = None
    joystick_left: List[float] = field(default_factory=list)
    joystick_right: List[float] = field(default_factory=list)
    mouse_velocity: List[float] = field(default_factory=list)
    mouse: int | None = None
    keyboard: int | None = None


class RemoteMonitor(Node):
    def __init__(self, rate_hz: float) -> None:
        super().__init__("remote_monitor")
        self.state = RemoteState()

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

        self.create_timer(max(1.0 / rate_hz, 0.02), self.render)

    def on_switch_left(self, msg: UInt8) -> None:
        self.state.switch_left = int(msg.data)

    def on_switch_right(self, msg: UInt8) -> None:
        self.state.switch_right = int(msg.data)

    def on_rotary_knob_switch(self, msg: UInt8) -> None:
        self.state.rotary_knob_switch = int(msg.data)

    def on_joystick_left(self, msg: Float32MultiArray) -> None:
        self.state.joystick_left = list(msg.data)

    def on_joystick_right(self, msg: Float32MultiArray) -> None:
        self.state.joystick_right = list(msg.data)

    def on_mouse_velocity(self, msg: Float32MultiArray) -> None:
        self.state.mouse_velocity = list(msg.data)

    def on_mouse(self, msg: UInt8) -> None:
        self.state.mouse = int(msg.data)

    def on_keyboard(self, msg: UInt16) -> None:
        self.state.keyboard = int(msg.data)

    def render(self) -> None:
        lines = [
            "",
            "RMCS Remote Monitor",
            "",
            f"switch left       : {format_switch(self.state.switch_left)}",
            f"switch right      : {format_switch(self.state.switch_right)}",
            f"rotary switch     : {format_switch(self.state.rotary_knob_switch)}",
            f"joystick left     : {format_vec2(self.state.joystick_left)}  [x, y]",
            f"joystick right    : {format_vec2(self.state.joystick_right)}  [x, y]",
            f"mouse velocity    : {format_vec2(self.state.mouse_velocity)}  [x, y]",
            f"mouse buttons     : {format_mouse_bits(self.state.mouse)}",
            f"keyboard          : {format_keyboard_bits(self.state.keyboard)}",
            "",
            "switch map        : 0=UNKNOWN 1=UP 2=DOWN 3=MIDDLE",
            "keyboard bit order: w s a d shift ctrl q e r f g z x c v b",
        ]

        print("\033[2J\033[H" + "\n".join(lines), end="", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Display RMCS remote controller state in real time.")
    parser.add_argument(
        "--rate",
        type=float,
        default=10.0,
        help="Screen refresh rate in Hz. Default: 10",
    )
    args = parser.parse_args()

    rclpy.init()
    node = RemoteMonitor(rate_hz=args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
