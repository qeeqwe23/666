#!/usr/bin/env python3
import ast
import math
import os
import subprocess
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import messagebox
from tkinter import ttk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


PARAMS = [
    "wheel_mit_p_max",
    "wheel_mit_v_max",
    "wheel_mit_kp_max",
    "wheel_mit_kd_max",
    "wheel_mit_t_max",
    "wheel_mit_vel",
    "wheel_mit_kp",
    "wheel_mit_kd",
    "wheel_mit_torque",
    "wheel_joint_mit_p_maxs",
    "wheel_joint_mit_v_maxs",
    "wheel_joint_mit_kp_maxs",
    "wheel_joint_mit_kd_maxs",
    "wheel_joint_mit_t_maxs",
    "wheel_joint_mit_vels",
    "wheel_joint_mit_kps",
    "wheel_joint_mit_kds",
    "wheel_joint_mit_torques",
]

GLOBAL_PARAMS = [
    "wheel_mit_p_max",
    "wheel_mit_v_max",
    "wheel_mit_kp_max",
    "wheel_mit_kd_max",
    "wheel_mit_t_max",
    "wheel_mit_vel",
    "wheel_mit_kp",
    "wheel_mit_kd",
    "wheel_mit_torque",
]

WHEEL_ARRAY_PARAMS = [
    "wheel_joint_mit_p_maxs",
    "wheel_joint_mit_v_maxs",
    "wheel_joint_mit_kp_maxs",
    "wheel_joint_mit_kd_maxs",
    "wheel_joint_mit_t_maxs",
    "wheel_joint_mit_vels",
    "wheel_joint_mit_kps",
    "wheel_joint_mit_kds",
    "wheel_joint_mit_torques",
]

WHEEL_SINGLE_PARAMS = [
    "joint_mit_p_max",
    "joint_mit_v_max",
    "joint_mit_kp_max",
    "joint_mit_kd_max",
    "joint_mit_t_max",
    "joint_mit_vel",
    "joint_mit_kp",
    "joint_mit_kd",
    "joint_mit_torque",
]

WHEEL_SINGLE_TO_ARRAY = {
    "joint_mit_p_max": "wheel_joint_mit_p_maxs",
    "joint_mit_v_max": "wheel_joint_mit_v_maxs",
    "joint_mit_kp_max": "wheel_joint_mit_kp_maxs",
    "joint_mit_kd_max": "wheel_joint_mit_kd_maxs",
    "joint_mit_t_max": "wheel_joint_mit_t_maxs",
    "joint_mit_vel": "wheel_joint_mit_vels",
    "joint_mit_kp": "wheel_joint_mit_kps",
    "joint_mit_kd": "wheel_joint_mit_kds",
    "joint_mit_torque": "wheel_joint_mit_torques",
}

DISPLAY_PARAMS = PARAMS + WHEEL_SINGLE_PARAMS


class CurveTopicBridge(Node):
    def __init__(self) -> None:
        super().__init__("rmcs_wheel_mit_gui_curve_bridge")
        self.lock = threading.Lock()
        self.latest = {"angle": None, "velocity": None, "torque": None}
        self.current_wheel = None
        self.subs = []
        self.set_wheel("wheel_1")
        self.get_logger().info(
            "curve bridge started: node=%s, domain=%s, localhost_only=%s"
            % (
                self.get_name(),
                os.environ.get("ROS_DOMAIN_ID", "<unset>"),
                os.environ.get("ROS_LOCALHOST_ONLY", "<unset>"),
            )
        )

    def _topic_for(self, wheel: str, key: str) -> str:
        return f"/chassis/omni/{wheel}/motor/{key}"

    def set_wheel(self, wheel: str) -> None:
        if wheel == self.current_wheel:
            return
        for sub in self.subs:
            self.destroy_subscription(sub)
        self.subs = []
        with self.lock:
            self.latest = {"angle": None, "velocity": None, "torque": None}
        self.current_wheel = wheel
        for key in ("angle", "velocity", "torque"):
            topic = self._topic_for(wheel, key)
            self.subs.append(
                self.create_subscription(
                    Float64, topic, lambda msg, k=key: self._cb(k, msg), 10
                )
            )
            self.get_logger().info("subscribed to %s" % topic)

    def _cb(self, key: str, msg: Float64) -> None:
        value = float(msg.data)
        if not math.isfinite(value):
            value = None
        with self.lock:
            self.latest[key] = value

    def snapshot(self):
        with self.lock:
            return dict(self.latest)


class WheelMitParamGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("RMCS Wheel MIT Parameter Panel")
        self.root.geometry("920x760")

        self.node_var = tk.StringVar(value="/engineer_hardware")
        self.status_var = tk.StringVar(value="Ready")
        self.auto_refresh_var = tk.BooleanVar(value=True)
        self.refresh_ms_var = tk.StringVar(value="500")
        self.param_scope_var = tk.StringVar(value="global")

        self.value_vars = {name: tk.StringVar(value="") for name in DISPLAY_PARAMS}
        self.param_rows = {}
        self.refresh_running = False
        self.cmd_lock = threading.Lock()
        self.curve_wheel_var = tk.StringVar(value="wheel_1")
        self.curve_auto_var = tk.BooleanVar(value=True)
        self.curve_refresh_ms_var = tk.StringVar(value="300")
        self.curve_window_sec_var = tk.StringVar(value="12")
        self.active_view = "params"
        self.curve_data = {
            "angle": deque(maxlen=1200),
            "velocity": deque(maxlen=1200),
            "torque": deque(maxlen=1200),
        }
        self.curve_time = deque(maxlen=1200)
        self.param_cache = {}

        rclpy.init(args=None)
        self.curve_bridge = CurveTopicBridge()
        self.spin_running = True
        self.spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self.spin_thread.start()

        self._build_layout()
        self._set_status(
            "ROS env: domain=%s localhost_only=%s node=%s"
            % (
                os.environ.get("ROS_DOMAIN_ID", "<unset>"),
                os.environ.get("ROS_LOCALHOST_ONLY", "<unset>"),
                self.curve_bridge.get_name(),
            )
        )
        self.refresh_all_async()
        self._schedule_refresh()
        self._schedule_curve()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_layout(self) -> None:
        top = tk.Frame(self.root, padx=10, pady=10)
        top.pack(fill=tk.X)

        tk.Label(top, text="Node:").grid(row=0, column=0, sticky="w")
        tk.Entry(top, textvariable=self.node_var, width=28).grid(row=0, column=1, sticky="w")
        tk.Label(top, text="Param Wheel:").grid(row=0, column=2, sticky="e")
        ttk.Combobox(
            top,
            textvariable=self.param_scope_var,
            state="readonly",
            width=12,
            values=["global", "wheel_1", "wheel_2", "wheel_3", "wheel_4"],
        ).grid(row=0, column=3, sticky="w", padx=(4, 6))
        tk.Button(top, text="Refresh All", command=self.refresh_all_async, width=12).grid(
            row=0, column=4, padx=6
        )
        tk.Button(top, text="Set All", command=self.set_all, width=12).grid(row=0, column=5)

        tk.Checkbutton(top, text="Auto Refresh", variable=self.auto_refresh_var).grid(
            row=1, column=0, sticky="w", pady=(8, 0)
        )
        tk.Label(top, text="Interval(ms):").grid(row=1, column=1, sticky="e", pady=(8, 0))
        tk.Entry(top, textvariable=self.refresh_ms_var, width=8).grid(
            row=1, column=2, sticky="w", pady=(8, 0)
        )

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 8))

        self.param_tab = tk.Frame(self.notebook)
        self.curve_tab = tk.Frame(self.notebook)
        self.notebook.add(self.param_tab, text="Params")
        self.notebook.add(self.curve_tab, text="Curves")
        self.notebook.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        table_wrap = tk.Frame(self.param_tab)
        table_wrap.pack(fill=tk.BOTH, expand=True)
        table_canvas = tk.Canvas(table_wrap, highlightthickness=0)
        table_scroll = tk.Scrollbar(table_wrap, orient="vertical", command=table_canvas.yview)
        table_canvas.configure(yscrollcommand=table_scroll.set)
        table_scroll.pack(side=tk.RIGHT, fill=tk.Y)
        table_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        table = tk.Frame(table_canvas, padx=6, pady=6)
        table_window = table_canvas.create_window((0, 0), window=table, anchor="nw")

        def _on_table_configure(_event=None):
            table_canvas.configure(scrollregion=table_canvas.bbox("all"))

        def _on_canvas_configure(event):
            table_canvas.itemconfigure(table_window, width=event.width)

        table.bind("<Configure>", _on_table_configure)
        table_canvas.bind("<Configure>", _on_canvas_configure)

        tk.Label(table, text="Parameter", width=28, anchor="w").grid(
            row=0, column=0, sticky="w", pady=(0, 6)
        )
        tk.Label(table, text="Value", width=20, anchor="w").grid(
            row=0, column=1, sticky="w", pady=(0, 6)
        )
        tk.Label(table, text="Actions", width=20, anchor="w").grid(
            row=0, column=2, sticky="w", pady=(0, 6)
        )

        for i, name in enumerate(DISPLAY_PARAMS, start=1):
            label = tk.Label(table, text=name, anchor="w", width=28)
            label.grid(row=i, column=0, sticky="w")
            entry = tk.Entry(table, textvariable=self.value_vars[name], width=22)
            entry.grid(row=i, column=1, sticky="w")
            action_frame = tk.Frame(table)
            action_frame.grid(row=i, column=2, sticky="w")
            tk.Button(
                action_frame, text="Get", width=7, command=lambda n=name: self.get_one_async(n)
            ).pack(side=tk.LEFT)
            tk.Button(
                action_frame, text="Set", width=7, command=lambda n=name: self.set_one(n)
            ).pack(side=tk.LEFT, padx=(6, 0))
            self.param_rows[name] = (label, entry, action_frame)

        self.param_scope_var.trace_add("write", self._on_param_scope_changed)
        self._apply_param_scope_filter()

        self._build_curve_tab(self.curve_tab)

        bottom = tk.Frame(self.root, padx=10, pady=10)
        bottom.pack(fill=tk.X)
        self.status_label = tk.Label(bottom, textvariable=self.status_var, anchor="w", fg="#0a5")
        self.status_label.pack(fill=tk.X)

    def _build_curve_tab(self, parent: tk.Frame) -> None:
        ctrl = tk.Frame(parent, padx=6, pady=6)
        ctrl.pack(fill=tk.X)

        tk.Label(ctrl, text="Wheel:").grid(row=0, column=0, sticky="w")
        wheel_menu = ttk.Combobox(
            ctrl,
            textvariable=self.curve_wheel_var,
            state="readonly",
            width=18,
            values=["wheel_1", "wheel_2", "wheel_3", "wheel_4"],
        )
        wheel_menu.grid(row=0, column=1, sticky="w", padx=(4, 8))

        tk.Checkbutton(ctrl, text="Auto Curve", variable=self.curve_auto_var).grid(
            row=0, column=2, sticky="w", padx=(0, 8)
        )
        tk.Label(ctrl, text="Curve Interval(ms):").grid(row=0, column=3, sticky="e")
        tk.Entry(ctrl, textvariable=self.curve_refresh_ms_var, width=8).grid(
            row=0, column=4, sticky="w", padx=(4, 8)
        )
        tk.Label(ctrl, text="Window(s):").grid(row=0, column=5, sticky="e")
        tk.Entry(ctrl, textvariable=self.curve_window_sec_var, width=6).grid(
            row=0, column=6, sticky="w", padx=(4, 8)
        )
        tk.Button(ctrl, text="Sample Once", command=self.sample_curve_once, width=12).grid(
            row=0, column=7, sticky="w"
        )
        tk.Button(ctrl, text="Clear", command=self.clear_curve, width=8).grid(
            row=0, column=8, sticky="w", padx=(8, 0)
        )

        self.curve_canvases = {}
        plot_frame = tk.Frame(parent, padx=6, pady=6)
        plot_frame.pack(fill=tk.BOTH, expand=True)

        for key in ("angle", "velocity", "torque"):
            row = tk.Frame(plot_frame)
            row.pack(fill=tk.BOTH, expand=True, pady=4)
            tk.Label(row, text=key, width=8, anchor="w").pack(side=tk.LEFT)
            canvas = tk.Canvas(row, width=820, height=170, bg="#111111", highlightthickness=1)
            canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
            self.curve_canvases[key] = canvas

        self.curve_wheel_var.trace_add("write", self._on_wheel_changed)

    def _run(self, cmd):
        with self.cmd_lock:
            try:
                return subprocess.run(
                    cmd, check=False, text=True, capture_output=True, timeout=5.0
                )
            except subprocess.TimeoutExpired:
                class _TimeoutResult:
                    returncode = 124
                    stdout = ""
                    stderr = "command timeout"
                return _TimeoutResult()

    @staticmethod
    def _parse_param_get_output(text: str):
        lines = text.strip().splitlines()
        if not lines:
            return None
        line = lines[-1]
        if ":" not in line:
            return None
        return line.split(":", 1)[1].strip()

    def _get_param_cli(self, node: str, name: str):
        res = self._run(["ros2", "param", "get", node, name])
        if res.returncode != 0:
            return None, (res.stderr.strip() or res.stdout.strip() or "cli get failed")
        value = self._parse_param_get_output(res.stdout)
        if value is None:
            return None, "cli get parse failed"
        return value, None

    def _dump_params_cli(self, node: str):
        res = self._run(["ros2", "param", "dump", node])
        if res.returncode != 0:
            return None, (res.stderr.strip() or res.stdout.strip() or "cli dump failed")
        try:
            lines = res.stdout.splitlines()
            in_params = False
            params = {}
            for line in lines:
                if line.strip() == "ros__parameters:":
                    in_params = True
                    continue
                if not in_params or not line.startswith("    "):
                    continue
                stripped = line.strip()
                if ":" not in stripped:
                    continue
                key, value_text = stripped.split(":", 1)
                key = key.strip()
                value_text = value_text.strip()
                if value_text == "":
                    continue
                try:
                    value = ast.literal_eval(value_text)
                except Exception:
                    if value_text.lower() == "true":
                        value = True
                    elif value_text.lower() == "false":
                        value = False
                    else:
                        try:
                            value = float(value_text)
                        except Exception:
                            value = value_text
                params[key] = value
            return params, None
        except Exception as exc:
            return None, f"dump parse failed: {exc}"

    def _set_param_cli(self, node: str, name: str, value: str):
        res = self._run(["ros2", "param", "set", node, name, value])
        if res.returncode != 0:
            return False, (res.stderr.strip() or res.stdout.strip() or "cli set failed")
        return True, None

    @staticmethod
    def _parse_float_array(raw: str):
        text = str(raw).strip()
        if not text.startswith("[") or not text.endswith("]"):
            return None
        inner = text[1:-1].strip()
        if inner == "":
            return []
        try:
            return [float(x.strip()) for x in inner.split(",")]
        except Exception:
            return None

    def _wheel_index(self):
        scope = self.param_scope_var.get().strip()
        if not scope.startswith("wheel_"):
            return None
        try:
            idx = int(scope.split("_", 1)[1]) - 1
        except Exception:
            return None
        return idx if 0 <= idx <= 3 else None

    def _get_param_best_effort(self, node: str, name: str):
        wheel_idx = self._wheel_index()
        if wheel_idx is not None and name in WHEEL_SINGLE_TO_ARRAY:
            backend = WHEEL_SINGLE_TO_ARRAY[name]
            cached = self.param_cache.get(backend, None)
            if isinstance(cached, list) and wheel_idx < len(cached):
                return cached[wheel_idx], "cache", None
            cli_value, cli_err = self._get_param_cli(node, backend)
            if cli_err is not None:
                return None, None, cli_err
            arr = self._parse_float_array(cli_value)
            if arr is None or wheel_idx >= len(arr):
                return None, None, f"invalid array value for {backend}"
            self.param_cache[backend] = arr
            return arr[wheel_idx], "cli", None

        if name in self.param_cache:
            return self.param_cache[name], "cache", None
        cli_value, cli_err = self._get_param_cli(node, name)
        if cli_err is None:
            self.param_cache[name] = cli_value
            return cli_value, "cli", None
        return None, None, cli_err

    def get_one_async(self, name: str) -> None:
        self._set_status(f"Getting {name}...")

        def _worker():
            try:
                node = self.node_var.get().strip()
                if not node:
                    self.root.after(0, lambda: self._set_status("Node name is empty", err=True))
                    return
                value, source, err = self._get_param_best_effort(node, name)
                if err is not None:
                    self.root.after(
                        0, lambda msg=err: self._set_status(f"Get failed: {msg}", err=True)
                    )
                    return
                self.root.after(0, lambda v=str(value): self.value_vars[name].set(v))
                self.root.after(
                    0, lambda v=value, s=source: self._set_status(f"Fetched {name} = {v} ({s})")
                )
            except Exception as exc:
                self.root.after(0, lambda: self._set_status(f"Get exception: {exc}", err=True))

        threading.Thread(target=_worker, daemon=True).start()

    def set_one(self, name: str) -> None:
        node = self.node_var.get().strip()
        value = self.value_vars[name].get().strip()
        if not node:
            self._set_status("Node name is empty")
            return
        if value == "":
            self._set_status(f"Value is empty: {name}")
            return
        wheel_idx = self._wheel_index()
        if wheel_idx is not None and name in WHEEL_SINGLE_TO_ARRAY:
            backend = WHEEL_SINGLE_TO_ARRAY[name]
            current_raw, get_err = self._get_param_cli(node, backend)
            if get_err is not None:
                self._set_status(f"Set failed: {get_err}", err=True)
                return
            arr = self._parse_float_array(current_raw)
            if arr is None:
                self._set_status(f"Set failed: invalid array in {backend}", err=True)
                return
            while len(arr) < 4:
                arr.append(0.0)
            try:
                arr[wheel_idx] = float(value)
            except ValueError:
                self._set_status(f"Set failed: value is not a number: {value}", err=True)
                return
            self.param_cache[backend] = arr[:]
            ok_cli, err_cli = self._set_param_cli(node, backend, str(arr))
        else:
            ok_cli, err_cli = self._set_param_cli(node, name, value)
            self.param_cache[name] = value
        if not ok_cli:
            self._set_status(err_cli or f"Set failed: {name}", err=True)
            return
        self._set_status(f"Set {name} = {value}")
        self.get_one_async(name)

    def refresh_all_async(self) -> None:
        if self.refresh_running:
            return
        self.refresh_running = True

        def _worker():
            try:
                node = self.node_var.get().strip()
                if not node:
                    self.root.after(0, lambda: self._set_status("Node name is empty", err=True))
                    return
                dumped, dump_err = self._dump_params_cli(node)
                if dumped is None:
                    self.root.after(
                        0,
                        lambda msg=dump_err: self._set_status(f"Refresh failed: {msg}", err=True),
                    )
                    return
                self.param_cache.update(dumped)
                for name in self._visible_param_names():
                    value, _src, err = self._get_param_best_effort(node, name)
                    if err is None:
                        self.root.after(0, lambda n=name, v=value: self.value_vars[n].set(str(v)))
            finally:
                self.refresh_running = False

        threading.Thread(target=_worker, daemon=True).start()

    def set_all(self) -> None:
        old_auto_refresh = self.auto_refresh_var.get()
        self.auto_refresh_var.set(False)
        for name in self._visible_param_names():
            self.set_one(name)
        self.auto_refresh_var.set(old_auto_refresh)
        messagebox.showinfo("Done", "All wheel MIT params have been sent.")

    def _visible_param_names(self):
        scope = self.param_scope_var.get().strip()
        if scope == "global":
            return GLOBAL_PARAMS
        if scope.startswith("wheel_"):
            return WHEEL_SINGLE_PARAMS
        return PARAMS

    def _apply_param_scope_filter(self):
        visible = set(self._visible_param_names())
        row = 1
        for name in DISPLAY_PARAMS:
            label, entry, action = self.param_rows[name]
            if name in visible:
                label.grid(row=row, column=0, sticky="w")
                entry.grid(row=row, column=1, sticky="w")
                action.grid(row=row, column=2, sticky="w")
                row += 1
            else:
                label.grid_remove()
                entry.grid_remove()
                action.grid_remove()

    def _on_param_scope_changed(self, *_args):
        self._apply_param_scope_filter()
        if self.active_view == "params":
            self.refresh_all_async()

    def _schedule_refresh(self) -> None:
        try:
            refresh_ms = max(200, int(self.refresh_ms_var.get().strip()))
        except ValueError:
            refresh_ms = 1000
        if self.auto_refresh_var.get() and self.active_view == "params":
            self.refresh_all_async()
        self.root.after(refresh_ms, self._schedule_refresh)

    def _schedule_curve(self) -> None:
        try:
            refresh_ms = max(100, int(self.curve_refresh_ms_var.get().strip()))
        except ValueError:
            refresh_ms = 300
        if self.curve_auto_var.get() and self.active_view == "curves":
            self.sample_curve_once()
        self.root.after(refresh_ms, self._schedule_curve)

    def sample_curve_once(self) -> None:
        sample = self.curve_bridge.snapshot()
        available_keys = [key for key in ("angle", "velocity", "torque") if sample[key] is not None]
        if not available_keys:
            self._set_status("Waiting for curve topics...", err=True)
            return
        now = time.time()
        self.curve_time.append(now)
        for key in ("angle", "velocity", "torque"):
            self.curve_data[key].append(sample[key] if sample[key] is not None else float("nan"))
        self._draw_curves()
        missing_keys = [key for key in ("angle", "velocity", "torque") if sample[key] is None]
        status = "Curve sample updated: " + ", ".join(
            f"{key}={sample[key]:.4f}" for key in available_keys
        )
        if missing_keys:
            status += " | missing: " + ", ".join(missing_keys)
        self._set_status(status, err=bool(missing_keys))

    def clear_curve(self) -> None:
        self.curve_time.clear()
        for key in self.curve_data:
            self.curve_data[key].clear()
        self._draw_curves()
        self._set_status("Curve cleared.")

    def _draw_curves(self) -> None:
        if not self.curve_time:
            for key, canvas in self.curve_canvases.items():
                canvas.delete("all")
                canvas.create_text(
                    20, 20, anchor="w", fill="#bbbbbb", text=f"{key}: waiting for samples..."
                )
            return

        try:
            window_s = max(2.0, float(self.curve_window_sec_var.get().strip()))
        except ValueError:
            window_s = 12.0

        t_end = self.curve_time[-1]
        t_start = t_end - window_s
        valid_idx = [i for i, t in enumerate(self.curve_time) if t >= t_start]
        if not valid_idx:
            valid_idx = list(range(len(self.curve_time)))

        for key, canvas in self.curve_canvases.items():
            canvas.delete("all")
            width = max(10, canvas.winfo_width())
            height = max(10, canvas.winfo_height())
            left_pad, right_pad, top_pad, bottom_pad = 72, 16, 14, 18
            plot_w = max(1, width - left_pad - right_pad)
            plot_h = max(1, height - top_pad - bottom_pad)

            points_data = [
                (self.curve_time[i], self.curve_data[key][i])
                for i in valid_idx
                if not isinstance(self.curve_data[key][i], float)
                or math.isfinite(self.curve_data[key][i])
            ]
            if not points_data:
                canvas.create_text(
                    20, 20, anchor="w", fill="#bbbbbb", text=f"{key}: waiting for samples..."
                )
                continue

            tvals = [item[0] for item in points_data]
            vals = [item[1] for item in points_data]
            v_min = min(vals)
            v_max = max(vals)
            if abs(v_max - v_min) < 1e-9:
                v_max += 1e-6
                v_min -= 1e-6

            canvas.create_rectangle(
                left_pad, top_pad, width - right_pad, height - bottom_pad, outline="#333333"
            )
            canvas.create_text(
                left_pad + 4,
                top_pad + 8,
                anchor="w",
                fill="#bbbbbb",
                text=f"{key}  min={v_min:.4f}  max={v_max:.4f}",
            )

            tick_count = 5
            for i in range(tick_count):
                yy = top_pad + (plot_h * i / (tick_count - 1))
                vv = v_max - (v_max - v_min) * i / (tick_count - 1)
                canvas.create_line(left_pad - 5, yy, left_pad, yy, fill="#666666")
                canvas.create_text(left_pad - 10, yy, anchor="e", fill="#9a9a9a", text=f"{vv:.2f}")

            points = []
            t0, t1 = tvals[0], tvals[-1]
            if t1 - t0 < 1e-9:
                t1 = t0 + 1e-6
            for t, v in zip(tvals, vals):
                x = left_pad + (t - t0) / (t1 - t0) * plot_w
                y = top_pad + (v_max - v) / (v_max - v_min) * plot_h
                points.extend([x, y])

            color = {"angle": "#47d16c", "velocity": "#4db5ff", "torque": "#ffa64d"}[key]
            if len(points) >= 4:
                canvas.create_line(*points, fill=color, width=2, smooth=True)
            else:
                canvas.create_oval(
                    points[0] - 2, points[1] - 2, points[0] + 2, points[1] + 2,
                    fill=color, outline=color
                )

            canvas.create_text(
                left_pad, height - 2, anchor="sw", fill="#9a9a9a", text=f"{window_s:.0f}s window"
            )
            canvas.create_text(width - right_pad, height - 2, anchor="se", fill="#9a9a9a", text="now")

    def _on_wheel_changed(self, *_args) -> None:
        wheel = self.curve_wheel_var.get().strip()
        self.curve_bridge.set_wheel(wheel)
        self.clear_curve()

    def _set_status(self, text: str, err: bool = False) -> None:
        self.status_var.set(text)
        self.status_label.configure(fg="#b00020" if err else "#0a5")

    def _spin_loop(self) -> None:
        while self.spin_running and rclpy.ok():
            rclpy.spin_once(self.curve_bridge, timeout_sec=0.05)

    def _on_tab_changed(self, _event=None) -> None:
        current = self.notebook.select()
        if current == str(self.param_tab):
            self.active_view = "params"
            self._set_status("Params view active. Curve sampling paused.")
            self.refresh_all_async()
        else:
            self.active_view = "curves"
            self._set_status("Curves view active. Param auto-refresh paused.")

    def on_close(self) -> None:
        self.spin_running = False
        try:
            if self.spin_thread.is_alive():
                self.spin_thread.join(timeout=0.5)
        except Exception:
            pass
        try:
            self.curve_bridge.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    WheelMitParamGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
