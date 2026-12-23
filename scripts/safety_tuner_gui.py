#!/usr/bin/env python3
import math
import os
import threading
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import yaml

DEFAULT_YAML_PATH = os.path.expanduser(
    '~/dev_ws/src/bot_one_v2/config/safety_params.yaml'
)

PARAM_SPECS = [
    ('t_delay', 'Reaction Delay (t_delay)', 0.00, 1.00, 0.01, 0.15, 's'),
    ('a_brake', 'Braking Decel (a_brake)', 0.20, 5.00, 0.05, 1.60, 'm/s²'),
    ('safety_margin', 'Safety Margin', 0.05, 1.50, 0.01, 0.35, 'm'),
    ('warning_margin', 'Warning Margin', 0.10, 2.50, 0.05, 0.80, 'm'),
    ('max_speed', 'Max Speed', 0.10, 2.00, 0.05, 0.80, 'm/s'),
    ('warning_speed', 'Warning Speed', 0.05, 1.00, 0.05, 0.30, 'm/s'),
    ('scan_timeout', 'Scan Timeout', 0.10, 3.00, 0.05, 0.50, 's'),
    ('front_half_angle_deg', 'Front Cone Half-Angle', 5.0, 90.0, 1.0, 30.0, '°'),
    ('control_rate_hz', 'Control Loop Rate', 5.0, 50.0, 1.0, 20.0, 'Hz'),
]

STATE_COLORS = {
    'SAFE_TO_MOVE': '#22c55e',
    'WARNING': '#f59e0b',
    'EMERGENCY': '#ef4444',
    'STOP': '#dc2626',
    'RECOVERY': '#3b82f6',
    'READY': '#38bdf8',
    'SELF_CHECK': '#a855f7',
    'BOOT': '#94a3b8',
}


class SafetyTunerNode(Node):
    def __init__(self, gui_ref):
        super().__init__('safety_tuner_gui')
        self.gui = gui_ref
        self.safety_state = 'WAITING...'
        self.speed = 0.0
        self.min_front_dist = float('inf')
        self.front_half_angle_rad = math.radians(30.0)
        self.lock = threading.Lock()

        self.param_client = self.create_client(
            SetParameters, '/safety_monitor_node/set_parameters'
        )
        self.create_subscription(String, '/safety/state', self.state_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

    def state_cb(self, msg: String):
        with self.lock:
            self.safety_state = msg.data

    def odom_cb(self, msg: Odometry):
        with self.lock:
            self.speed = float(msg.twist.twist.linear.x)

    def scan_cb(self, msg: LaserScan):
        with self.lock:
            half = self.front_half_angle_rad
        min_d = float('inf')
        angle = msg.angle_min
        for r in msg.ranges:
            if -half <= angle <= half:
                if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                    if r < min_d:
                        min_d = r
            angle += msg.angle_increment
        with self.lock:
            self.min_front_dist = min_d

    def send_params(self, values_dict, on_done=None):
        if not self.param_client.service_is_ready():
            if on_done:
                on_done(False, 'safety_monitor_node service not available')
            return

        req = SetParameters.Request()
        for name, val in values_dict.items():
            p = Parameter()
            p.name = name
            pv = ParameterValue()
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = float(val)
            p.value = pv
            req.parameters.append(p)
            if name == 'front_half_angle_deg':
                with self.lock:
                    self.front_half_angle_rad = math.radians(float(val))

        future = self.param_client.call_async(req)

        def _handle(fut):
            try:
                res = fut.result()
                all_ok = all(r.successful for r in res.results)
                msg = 'Applied live' if all_ok else ', '.join(
                    r.reason for r in res.results if not r.successful
                )
                if on_done:
                    on_done(all_ok, msg)
            except Exception as exc:
                if on_done:
                    on_done(False, str(exc))

        future.add_done_callback(_handle)


class SafetyTunerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title('bot_one_v2 — Safety Monitor Live Tuner')
        self.root.geometry('720x700')
        self.root.configure(bg='#0f172a')
        self.root.minsize(640, 620)

        self.node = SafetyTunerNode(self)
        self.vars = {}
        self.val_labels = {}
        self.debounce_jobs = {}

        self._load_initial_values()
        self._build_styles()
        self._build_ui()

        self.running = True
        self.ros_thread = threading.Thread(target=self._spin_ros, daemon=True)
        self.ros_thread.start()

        self.root.after(100, self._refresh_telemetry)
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

    def _load_initial_values(self):
        loaded = {}
        if os.path.exists(DEFAULT_YAML_PATH):
            try:
                with open(DEFAULT_YAML_PATH, 'r') as f:
                    data = yaml.safe_load(f) or {}
                loaded = data.get('safety_monitor_node', {}).get('ros__parameters', {})
            except Exception:
                loaded = {}

        for name, _, vmin, vmax, _, default, _ in PARAM_SPECS:
            val = float(loaded.get(name, default))
            val = max(vmin, min(vmax, val))
            self.vars[name] = tk.DoubleVar(value=val)

    def _build_styles(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TScale', background='#1e293b', troughcolor='#0f172a')

    def _build_ui(self):
        header = tk.Frame(self.root, bg='#1e293b', pady=12, padx=16)
        header.pack(fill='x')

        tk.Label(
            header,
            text='bot_one_v2 • Safety Monitor Live Tuner',
            bg='#1e293b',
            fg='#f8fafc',
            font=('Helvetica', 16, 'bold'),
        ).pack(side='left')

        self.state_badge = tk.Label(
            header,
            text='WAITING...',
            bg='#475569',
            fg='#ffffff',
            font=('Helvetica', 11, 'bold'),
            padx=12,
            pady=4,
        )
        self.state_badge.pack(side='right')

        tele = tk.Frame(self.root, bg='#0f172a', pady=10, padx=16)
        tele.pack(fill='x')

        self.card_dist = self._make_card(tele, 'Front Obstacle', '— m')
        self.card_speed = self._make_card(tele, 'Speed (v)', '— m/s')
        self.card_dstop = self._make_card(tele, 'd_stop', '— m')
        self.card_demerg = self._make_card(tele, 'Emergency Zone', '— m')

        panel = tk.Frame(self.root, bg='#1e293b', padx=16, pady=12)
        panel.pack(fill='both', expand=True, padx=16, pady=4)

        for row_idx, (name, label, vmin, vmax, step, _, unit) in enumerate(PARAM_SPECS):
            tk.Label(
                panel,
                text=label,
                bg='#1e293b',
                fg='#e2e8f0',
                font=('Helvetica', 11),
                anchor='w',
                width=24,
            ).grid(row=row_idx, column=0, sticky='w', pady=7)

            ttk.Scale(
                panel,
                from_=vmin,
                to=vmax,
                orient='horizontal',
                variable=self.vars[name],
                command=lambda _v, n=name, s=step: self._on_slider_move(n, s),
            ).grid(row=row_idx, column=1, sticky='ew', padx=12, pady=7)

            val_lbl = tk.Label(
                panel,
                text=self._fmt(self.vars[name].get(), step, unit),
                bg='#0f172a',
                fg='#38bdf8',
                font=('Courier', 11, 'bold'),
                width=11,
                anchor='e',
                padx=6,
                pady=2,
            )
            val_lbl.grid(row=row_idx, column=2, sticky='e', pady=7)
            self.val_labels[name] = (val_lbl, step, unit)

        panel.columnconfigure(1, weight=1)

        btns = tk.Frame(self.root, bg='#0f172a', padx=16, pady=12)
        btns.pack(fill='x')

        self._make_button(btns, 'Push All Live', '#2563eb', self._push_all).pack(side='left', padx=(0, 8))
        self._make_button(btns, 'Save to YAML', '#16a34a', self._save_yaml).pack(side='left', padx=8)
        self._make_button(btns, 'Reset Defaults', '#475569', self._reset_defaults).pack(side='left', padx=8)

        self.status_var = tk.StringVar(value='Ready — connect to /safety_monitor_node/set_parameters')
        tk.Label(
            self.root,
            textvariable=self.status_var,
            bg='#020617',
            fg='#94a3b8',
            font=('Courier', 10),
            anchor='w',
            padx=16,
            pady=6,
        ).pack(fill='x', side='bottom')

    def _make_card(self, parent, title, initial):
        frame = tk.Frame(parent, bg='#1e293b', padx=10, pady=8)
        frame.pack(side='left', fill='x', expand=True, padx=4)
        tk.Label(frame, text=title, bg='#1e293b', fg='#94a3b8', font=('Helvetica', 9)).pack()
        val_lbl = tk.Label(frame, text=initial, bg='#1e293b', fg='#f8fafc', font=('Courier', 13, 'bold'))
        val_lbl.pack()
        return val_lbl

    def _make_button(self, parent, text, color, cmd):
        return tk.Button(
            parent, text=text, command=cmd, bg=color, fg='#0f172a', highlightbackground=color,
            activebackground=color, activeforeground='#0f172a',
            relief='flat', font=('Helvetica', 11, 'bold'),
            padx=14, pady=7, cursor='hand2',
        )

    def _fmt(self, val, step, unit):
        decimals = 0 if step >= 1.0 else (1 if step >= 0.1 else 2)
        return f'{val:.{decimals}f} {unit}'

    def _on_slider_move(self, name, step):
        raw = self.vars[name].get()
        snapped = round(raw / step) * step
        self.vars[name].set(snapped)
        val_lbl, s, unit = self.val_labels[name]
        val_lbl.config(text=self._fmt(snapped, s, unit))

        if name in self.debounce_jobs:
            self.root.after_cancel(self.debounce_jobs[name])
        self.debounce_jobs[name] = self.root.after(
            60, lambda n=name, v=snapped: self._push_single(n, v)
        )

    def _push_single(self, name, value):
        self.node.send_params(
            {name: value},
            on_done=lambda ok, msg: self.root.after(
                0, lambda: self.status_var.set(f'[{"OK" if ok else "ERR"}] {name} = {value:.3g} ({msg})')
            ),
        )

    def _push_all(self):
        payload = {name: float(self.vars[name].get()) for name, *_ in PARAM_SPECS}
        self.node.send_params(
            payload,
            on_done=lambda ok, msg: self.root.after(
                0, lambda: self.status_var.set(f'[{"OK" if ok else "ERR"}] Pushed all {len(payload)} params ({msg})')
            ),
        )

    def _reset_defaults(self):
        for name, _, _, _, step, default, unit in PARAM_SPECS:
            self.vars[name].set(default)
            val_lbl, _, _ = self.val_labels[name]
            val_lbl.config(text=self._fmt(default, step, unit))
        self._push_all()

    def _save_yaml(self):
        params_out = {'use_sim_time': True}
        for name, _, _, _, step, _, _ in PARAM_SPECS:
            v = float(self.vars[name].get())
            params_out[name] = round(v, 0 if step >= 1.0 else 3)

        doc = {'safety_monitor_node': {'ros__parameters': params_out}}
        try:
            os.makedirs(os.path.dirname(DEFAULT_YAML_PATH), exist_ok=True)
            with open(DEFAULT_YAML_PATH, 'w') as f:
                yaml.safe_dump(doc, f, sort_keys=False)
            self.status_var.set(f'[SAVED] Wrote {DEFAULT_YAML_PATH}')
            messagebox.showinfo('Saved', f'Parameters saved to:\n{DEFAULT_YAML_PATH}')
        except Exception as exc:
            self.status_var.set(f'[ERR] Save failed: {exc}')
            messagebox.showerror('Save Failed', str(exc))

    def _refresh_telemetry(self):
        if not self.running:
            return
        with self.node.lock:
            state = self.node.safety_state
            dist = self.node.min_front_dist
            speed = abs(self.node.speed)

        t_delay = float(self.vars['t_delay'].get())
        a_brake = max(0.01, float(self.vars['a_brake'].get()))
        safety_margin = float(self.vars['safety_margin'].get())
        d_stop = speed * t_delay + (speed * speed) / (2.0 * a_brake)
        d_emerg = d_stop + safety_margin

        self.state_badge.config(text=state, bg=STATE_COLORS.get(state, '#475569'))
        self.card_dist.config(text=f'{dist:.2f} m' if math.isfinite(dist) else '∞ m')
        self.card_speed.config(text=f'{speed:.2f} m/s')
        self.card_dstop.config(text=f'{d_stop:.2f} m')
        self.card_demerg.config(text=f'{d_emerg:.2f} m')

        self.root.after(100, self._refresh_telemetry)

    def _spin_ros(self):
        while self.running and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _on_close(self):
        self.running = False
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self.root.destroy()


def main():
    rclpy.init()
    root = tk.Tk()
    SafetyTunerApp(root)
    root.mainloop()


if __name__ == '__main__':
    main()
