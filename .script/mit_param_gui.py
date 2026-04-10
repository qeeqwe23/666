#!/usr/bin/env python3
import subprocess
import threading
import tkinter as tk
from tkinter import messagebox


PARAMS = [
    "arm_mit_p_max",
    "arm_mit_v_max",
    "arm_mit_kp_max",
    "arm_mit_kd_max",
    "arm_mit_t_max",
    "arm_mit_vel",
    "arm_mit_kp",
    "arm_mit_kd",
    "arm_mit_torque",
]


class MitParamGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("RMCS MIT Parameter Panel")
        self.root.geometry("760x520")

        self.node_var = tk.StringVar(value="/engineer_hardware")
        self.status_var = tk.StringVar(value="Ready")
        self.auto_refresh_var = tk.BooleanVar(value=True)
        self.refresh_ms_var = tk.StringVar(value="1000")

        self.value_vars = {name: tk.StringVar(value="") for name in PARAMS}
        self.refresh_running = False

        self._build_layout()
        self.refresh_all()
        self._schedule_refresh()

    def _build_layout(self) -> None:
        top = tk.Frame(self.root, padx=10, pady=10)
        top.pack(fill=tk.X)

        tk.Label(top, text="Node:").grid(row=0, column=0, sticky="w")
        tk.Entry(top, textvariable=self.node_var, width=28).grid(row=0, column=1, sticky="w")
        tk.Button(top, text="Refresh All", command=self.refresh_all_async, width=12).grid(
            row=0, column=2, padx=6
        )
        tk.Button(top, text="Set All", command=self.set_all, width=12).grid(row=0, column=3)

        tk.Checkbutton(top, text="Auto Refresh", variable=self.auto_refresh_var).grid(
            row=1, column=0, sticky="w", pady=(8, 0)
        )
        tk.Label(top, text="Interval(ms):").grid(row=1, column=1, sticky="e", pady=(8, 0))
        tk.Entry(top, textvariable=self.refresh_ms_var, width=8).grid(
            row=1, column=2, sticky="w", pady=(8, 0)
        )

        table = tk.Frame(self.root, padx=10, pady=6)
        table.pack(fill=tk.BOTH, expand=True)

        tk.Label(table, text="Parameter", width=28, anchor="w").grid(
            row=0, column=0, sticky="w", pady=(0, 6)
        )
        tk.Label(table, text="Value", width=20, anchor="w").grid(
            row=0, column=1, sticky="w", pady=(0, 6)
        )
        tk.Label(table, text="Actions", width=20, anchor="w").grid(
            row=0, column=2, sticky="w", pady=(0, 6)
        )

        for i, name in enumerate(PARAMS, start=1):
            tk.Label(table, text=name, anchor="w", width=28).grid(row=i, column=0, sticky="w")
            tk.Entry(table, textvariable=self.value_vars[name], width=22).grid(
                row=i, column=1, sticky="w"
            )
            action_frame = tk.Frame(table)
            action_frame.grid(row=i, column=2, sticky="w")
            tk.Button(
                action_frame, text="Get", width=7, command=lambda n=name: self.get_one(n)
            ).pack(side=tk.LEFT)
            tk.Button(
                action_frame, text="Set", width=7, command=lambda n=name: self.set_one(n)
            ).pack(side=tk.LEFT, padx=(6, 0))

        bottom = tk.Frame(self.root, padx=10, pady=10)
        bottom.pack(fill=tk.X)
        self.status_label = tk.Label(bottom, textvariable=self.status_var, anchor="w", fg="#0a5")
        self.status_label.pack(fill=tk.X)

    def _run(self, cmd):
        try:
            return subprocess.run(
                cmd, check=False, text=True, capture_output=True, timeout=1.5
            )
        except subprocess.TimeoutExpired:
            class _TimeoutResult:
                returncode = 124
                stdout = ""
                stderr = "command timeout"
            return _TimeoutResult()

    def get_one(self, name: str) -> None:
        node = self.node_var.get().strip()
        if not node:
            self._set_status("Node name is empty")
            return
        res = self._run(["ros2", "param", "get", node, name])
        if res.returncode != 0:
            self._set_status(res.stderr.strip() or f"Get failed: {name}", err=True)
            return
        line = res.stdout.strip().splitlines()[-1] if res.stdout.strip() else ""
        if ":" in line:
            value = line.split(":", 1)[1].strip()
            self.value_vars[name].set(value)
            self._set_status(f"Fetched {name} = {value}")
        else:
            self._set_status(f"Unexpected output for {name}", err=True)

    def set_one(self, name: str) -> None:
        node = self.node_var.get().strip()
        value = self.value_vars[name].get().strip()
        if not node:
            self._set_status("Node name is empty")
            return
        if value == "":
            self._set_status(f"Value is empty: {name}")
            return
        res = self._run(["ros2", "param", "set", node, name, value])
        if res.returncode != 0:
            self._set_status(res.stderr.strip() or f"Set failed: {name}", err=True)
            return
        self._set_status(f"Set {name} = {value}")
        self.get_one(name)

    def refresh_all(self) -> None:
        for name in PARAMS:
            self.get_one(name)

    def set_all(self) -> None:
        for name in PARAMS:
            self.set_one(name)
        messagebox.showinfo("Done", "All MIT params have been sent.")

    def _set_status(self, text: str, err: bool = False) -> None:
        self.status_var.set(text)
        color = "#b00020" if err else "#0a5"
        self.status_label.configure(fg=color)

    def _schedule_refresh(self) -> None:
        try:
            refresh_ms = max(200, int(self.refresh_ms_var.get().strip()))
        except ValueError:
            refresh_ms = 1000
        if self.auto_refresh_var.get():
            self.refresh_all_async()
        self.root.after(refresh_ms, self._schedule_refresh)

    def refresh_all_async(self) -> None:
        if self.refresh_running:
            return
        self.refresh_running = True

        def _worker():
            try:
                for name in PARAMS:
                    node = self.node_var.get().strip()
                    if not node:
                        self.root.after(0, lambda: self._set_status("Node name is empty", err=True))
                        return
                    res = self._run(["ros2", "param", "get", node, name])
                    if res.returncode != 0:
                        self.root.after(
                            0, lambda msg=(res.stderr.strip() or f"Get failed: {name}"): self._set_status(msg, err=True)
                        )
                        continue
                    line = res.stdout.strip().splitlines()[-1] if res.stdout.strip() else ""
                    if ":" in line:
                        value = line.split(":", 1)[1].strip()
                        self.root.after(0, lambda n=name, v=value: self.value_vars[n].set(v))
            finally:
                self.refresh_running = False

        threading.Thread(target=_worker, daemon=True).start()


def main() -> None:
    root = tk.Tk()
    MitParamGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
