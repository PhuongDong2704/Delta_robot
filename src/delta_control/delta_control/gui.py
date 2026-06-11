#!/usr/bin/env python3
import bisect
import csv
import math
import queue
import threading
import time
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from delta_control.kinematics import DeltaGeometry2, DeltaIKError, DeltaKinematics2
from delta_control.workspace import calculate_workspace_surface


class DeltaControlNode(Node):
    def __init__(self):
        super().__init__("delta_control_gui")

        self.declare_parameter("rb", 0.130)
        self.declare_parameter("rp", 0.0238676)
        self.declare_parameter("l1", 0.080)
        self.declare_parameter("l2", 0.39485)
        self.declare_parameter("home_x", 0.0)
        self.declare_parameter("home_y", 0.0)
        self.declare_parameter("home_z", -0.361867)
        self.declare_parameter("motor_plane_z", -0.020)
        self.declare_parameter("motor_offset", 0.0813412)

        offset = self.get_parameter("motor_offset").value
        self.geometry = DeltaGeometry2(
            rb=self.get_parameter("rb").value,
            rp=self.get_parameter("rp").value,
            l1=self.get_parameter("l1").value,
            l2=self.get_parameter("l2").value,
            home_x=self.get_parameter("home_x").value,
            home_y=self.get_parameter("home_y").value,
            home_z=self.get_parameter("home_z").value,
            motor_plane_z=self.get_parameter("motor_plane_z").value,
            motor_offset_1=offset,
            motor_offset_2=offset,
            motor_offset_3=offset,
        )

        self.trajectory_pub = self.create_publisher(
            Float64MultiArray,
            "/kinematic2/joint_trajectory_ros",
            10,
        )
        self.joint_ref_pub = self.create_publisher(
            Float64MultiArray,
            "/kinematic2/joint_ref_ros",
            10,
        )
        self.feedback_xyz = None
        self.feedback_theta = None
        self.feedback_xyz_speed = 0.0
        self.feedback_theta_speed = (0.0, 0.0, 0.0)
        self.create_subscription(
            Float64MultiArray,
            "/delta_robot/feedback_xyz",
            self._on_xyz,
            10,
        )
        self.create_subscription(
            Float64MultiArray,
            "/delta_robot/feedback_theta",
            self._on_theta,
            10,
        )

    def _on_xyz(self, msg):
        if len(msg.data) >= 3 and all(math.isfinite(v) for v in msg.data[:3]):
            now = time.perf_counter()
            xyz = tuple(float(v) for v in msg.data[:3])

            if self.feedback_xyz is not None and self.feedback_xyz_time is not None:
                dt = now - self.feedback_xyz_time
                if dt > 1e-9:
                    self.feedback_xyz_speed = math.dist(self.feedback_xyz, xyz) / dt

            self.feedback_xyz = xyz
            self.feedback_xyz_time = now

    def _on_theta(self, msg):
        if len(msg.data) >= 3 and all(math.isfinite(v) for v in msg.data[:3]):
            now = time.perf_counter()
            theta = tuple(float(v) for v in msg.data[:3])

            if self.feedback_theta is not None and self.feedback_theta_time is not None:
                dt = now - self.feedback_theta_time
                if dt > 1e-9:
                    self.feedback_theta_speed = tuple(
                        math.atan2(
                            math.sin(theta[i] - self.feedback_theta[i]),
                            math.cos(theta[i] - self.feedback_theta[i]),
                        )
                        / dt
                        for i in range(3)
                    )

            self.feedback_theta = theta
            self.feedback_theta_time = now

    def publish_trajectory(self, samples, trajectory_id):
        data = [float(trajectory_id), float(len(samples))]
        for sample in samples:
            data.extend(
                [
                    float(sample["t"]),
                    *[float(v) for v in sample["q"]],
                    *[float(v) for v in sample["q_dot"]],
                    *[float(v) for v in sample["q_ddot"]],
                ]
            )
        msg = Float64MultiArray()
        msg.data = data
        self.trajectory_pub.publish(msg)

    def publish_joint_reference(self, q, q_dot=(0.0, 0.0, 0.0)):
        msg = Float64MultiArray()
        msg.data = [*[float(v) for v in q], *[float(v) for v in q_dot]]
        self.joint_ref_pub.publish(msg)


class DeltaControlApp:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.solver = DeltaKinematics2(geometry=node.geometry)
        self.trajectory_id = 0
        self.last_samples = []
        self.sample_row_ids = []
        self.monitor_after_id = None
        self.monitor_start_time = None
        self.monitor_samples = []
        self.monitor_sample_times = []
        self.settle_count = 0
        self.settle_tol_mm = 2.0
        self.settle_timeout_s = 15.0
        self.jog_after_id = None
        self.jog_delay_id = None
        self.held_jog_direction = None
        self.jog_stream_active = False
        self.jog_stream_point = None
        self.jog_stream_q = None
        self.jog_stream_model_q = None
        self.jog_stream_period = 0.05
        self.workspace_running = False
        self.workspace_results = queue.Queue()
        self.workspace_divisions = tk.IntVar(value=100)
        self.last_target = (
            self.solver.g.home_x,
            self.solver.g.home_y,
            self.solver.g.home_z,
        )

        self.root.title("Delta 4DOF Control")
        self.root.geometry("1400x820")
        self.root.minsize(1100, 700)

        self.step_mm = tk.DoubleVar(value=5.0)
        self.jog_time = tk.DoubleVar(value=0.6)
        self.x_mm = tk.DoubleVar(value=self.solver.g.home_x * 1000.0)
        self.y_mm = tk.DoubleVar(value=self.solver.g.home_y * 1000.0)
        self.z_mm = tk.DoubleVar(value=self.solver.g.home_z * 1000.0)
        self.duration = tk.DoubleVar(value=3.0)
        self.waypoints = tk.IntVar(value=61)
        self.status = tk.StringVar(value="San sang")
        self.feedback = tk.StringVar(value="Feedback: dang cho Gazebo...")
        self.summary = tk.StringVar(value="Chua co quy dao")

        self.circle_cx = tk.DoubleVar(value=0.0)
        self.circle_cy = tk.DoubleVar(value=0.0)
        self.circle_cz = tk.DoubleVar(value=round(self.solver.g.home_z * 1000.0, 3))
        self.circle_radius = tk.DoubleVar(value=50.0)
        self.circle_duration = tk.DoubleVar(value=6.0)
        self.circle_n = tk.IntVar(value=121)
        self.circle_plane = tk.StringVar(value="XY")

        self._configure_style()
        self._build_ui()
        self.root.bind("<ButtonRelease-1>", self._stop_hold_jog, add="+")
        self.root.after(20, self._spin_ros)
        self.root.after(100, self._refresh_feedback)

    def _configure_style(self):
        style = ttk.Style()
        style.configure("Title.TLabel", font=("DejaVu Sans", 17, "bold"))
        style.configure("Section.TLabelframe.Label", font=("DejaVu Sans", 11, "bold"))
        style.configure("Jog.TButton", font=("DejaVu Sans", 12, "bold"), padding=10)
        style.configure("Primary.TButton", font=("DejaVu Sans", 10, "bold"), padding=8)
        style.configure("Treeview", font=("DejaVu Sans Mono", 9), rowheight=20)
        style.configure("Treeview.Heading", font=("DejaVu Sans", 9, "bold"))

    def _build_ui(self):
        shell = ttk.Frame(self.root, padding=14)
        shell.pack(fill="both", expand=True)

        header = ttk.Frame(shell)
        header.pack(fill="x", pady=(0, 10))
        ttk.Label(header, text="Delta 4DOF Control", style="Title.TLabel").pack(side="left")
        ttk.Label(header, textvariable=self.status).pack(side="right")

        panels = ttk.Panedwindow(shell, orient="horizontal")
        panels.pack(fill="x")

        jog_panel = ttk.LabelFrame(
            panels,
            text="Bang 1 - Dieu khien bang mui ten",
            style="Section.TLabelframe",
            padding=12,
        )
        target_panel = ttk.LabelFrame(
            panels,
            text="Bang 2 - Toa do va quy hoach quy dao",
            style="Section.TLabelframe",
            padding=12,
        )
        panels.add(jog_panel, weight=1)
        panels.add(target_panel, weight=1)

        self._build_jog_panel(jog_panel)
        self._build_target_panel(target_panel)

        circle_section = ttk.LabelFrame(
            shell,
            text="Bang 3 - Quy dao tron",
            style="Section.TLabelframe",
            padding=10,
        )
        circle_section.pack(fill="x", pady=(8, 0))
        self._build_circle_panel(circle_section)

        feedback_frame = ttk.Frame(shell)
        feedback_frame.pack(fill="x", pady=(10, 6))
        ttk.Label(feedback_frame, textvariable=self.feedback, foreground="#135d9c").pack(
            side="left"
        )
        ttk.Label(feedback_frame, textvariable=self.summary).pack(side="right")

        table_frame = ttk.LabelFrame(
            shell,
            text="Quy dao da lap",
            style="Section.TLabelframe",
            padding=6,
        )
        table_frame.pack(fill="both", expand=True)

        columns = (
            "i",
            "t",
            "x_ref",
            "x_act",
            "y_ref",
            "y_act",
            "z_ref",
            "z_act",
            "v_ref",
            "v_act",
            "q1_ref",
            "q1_act",
            "q2_ref",
            "q2_act",
            "q3_ref",
            "q3_act",
            "qd_ref",
            "qd_act",
            "e_xyz",
            "e_q",
        )

        self.table = ttk.Treeview(table_frame, columns=columns, show="headings", height=13)

        labels = {
            "i": "#",
            "t": "t",
            "x_ref": "X ref",
            "x_act": "X act",
            "y_ref": "Y ref",
            "y_act": "Y act",
            "z_ref": "Z ref",
            "z_act": "Z act",
            "v_ref": "v ref",
            "v_act": "v act",
            "q1_ref": "q1 ref",
            "q1_act": "q1 act",
            "q2_ref": "q2 ref",
            "q2_act": "q2 act",
            "q3_ref": "q3 ref",
            "q3_act": "q3 act",
            "qd_ref": "qd ref",
            "qd_act": "qd act",
            "e_xyz": "e XYZ",
            "e_q": "e q",
        }

        widths = {
            "i": 45,
            "t": 65,
            "x_ref": 75,
            "x_act": 75,
            "y_ref": 75,
            "y_act": 75,
            "z_ref": 75,
            "z_act": 75,
            "v_ref": 70,
            "v_act": 70,
            "q1_ref": 75,
            "q1_act": 75,
            "q2_ref": 75,
            "q2_act": 75,
            "q3_ref": 75,
            "q3_act": 75,
            "qd_ref": 70,
            "qd_act": 70,
            "e_xyz": 70,
            "e_q": 70,
        }

        for column in columns:
            self.table.heading(column, text=labels[column])
            self.table.column(column, width=widths[column], anchor="center", stretch=False)

        scroll_y = ttk.Scrollbar(table_frame, orient="vertical", command=self.table.yview)
        scroll_x = ttk.Scrollbar(table_frame, orient="horizontal", command=self.table.xview)

        self.table.configure(
            yscrollcommand=scroll_y.set,
            xscrollcommand=scroll_x.set,
        )

        scroll_y.pack(side="right", fill="y")
        scroll_x.pack(side="bottom", fill="x")
        self.table.pack(side="left", fill="both", expand=True)
    def _build_jog_panel(self, parent):
        settings = ttk.Frame(parent)
        settings.pack(fill="x", pady=(0, 10))
        ttk.Label(settings, text="Buoc (mm)").grid(row=0, column=0, sticky="w")
        ttk.Spinbox(
            settings,
            from_=0.1,
            to=100.0,
            increment=0.5,
            textvariable=self.step_mm,
            width=9,
        ).grid(row=0, column=1, padx=(6, 16))
        ttk.Label(settings, text="Thoi gian (s)").grid(row=0, column=2, sticky="w")
        ttk.Spinbox(
            settings,
            from_=0.1,
            to=10.0,
            increment=0.1,
            textvariable=self.jog_time,
            width=9,
        ).grid(row=0, column=3, padx=6)

        pad = ttk.Frame(parent)
        pad.pack(pady=4)
        self._create_hold_jog_button(pad, "\u2191  Y+", (0, 1, 0)).grid(
            row=0, column=1, padx=5, pady=5, sticky="ew"
        )
        self._create_hold_jog_button(pad, "\u2190  X-", (-1, 0, 0)).grid(
            row=1, column=0, padx=5, pady=5, sticky="ew"
        )
        ttk.Button(
            pad, text="HOME", style="Primary.TButton", command=self._go_home
        ).grid(row=1, column=1, padx=5, pady=5, sticky="ew")
        self._create_hold_jog_button(pad, "X+  \u2192", (1, 0, 0)).grid(
            row=1, column=2, padx=5, pady=5, sticky="ew"
        )
        self._create_hold_jog_button(pad, "\u2193  Y-", (0, -1, 0)).grid(
            row=2, column=1, padx=5, pady=5, sticky="ew"
        )
        self._create_hold_jog_button(pad, "Z \u2191", (0, 0, 1)).grid(
            row=0, column=3, padx=(18, 5), pady=5, sticky="ew"
        )
        self._create_hold_jog_button(pad, "Z \u2193", (0, 0, -1)).grid(
            row=2, column=3, padx=(18, 5), pady=5, sticky="ew"
        )

        ttk.Label(
            parent,
            text="Bam mot lan de di mot buoc. Nhan giu de tiep tuc jog, tha chuot de dung.",
            wraplength=430,
        ).pack(anchor="w", pady=(10, 0))

    def _create_hold_jog_button(self, parent, text, direction):
        button = ttk.Button(parent, text=text, style="Jog.TButton")
        button.bind(
            "<ButtonPress-1>",
            lambda _event, value=direction: self._start_hold_jog(value),
        )
        return button

    def _build_target_panel(self, parent):
        grid = ttk.Frame(parent)
        grid.pack(fill="x")

        fields = (
            ("X (mm)", self.x_mm),
            ("Y (mm)", self.y_mm),
            ("Z (mm)", self.z_mm),
            ("Thoi gian T (s)", self.duration),
            ("So waypoint N", self.waypoints),
        )
        for row, (label, variable) in enumerate(fields):
            ttk.Label(grid, text=label).grid(row=row, column=0, padx=4, pady=5, sticky="w")
            ttk.Entry(grid, textvariable=variable, width=18).grid(
                row=row, column=1, padx=4, pady=5, sticky="ew"
            )
        grid.columnconfigure(1, weight=1)

        buttons = ttk.Frame(parent)
        buttons.pack(fill="x", pady=(12, 0))
        ttk.Button(
            buttons,
            text="Lap quy dao",
            command=self._plan_from_fields,
        ).pack(side="left", fill="x", expand=True, padx=(0, 4))
        ttk.Button(
            buttons,
            text="Chay quy dao",
            style="Primary.TButton",
            command=self._execute_from_fields,
        ).pack(side="left", fill="x", expand=True, padx=4)
        ttk.Button(
            buttons,
            text="Xuat CSV",
            command=self._export_csv,
        ).pack(side="left", fill="x", expand=True, padx=(4, 0))

        self.workspace_button = ttk.Button(
            parent,
            text="RUN WORKSPACE",
            style="Primary.TButton",
            command=self._run_workspace,
        )
        self.workspace_button.pack(fill="x", pady=(10, 0))
        workspace_settings = ttk.Frame(parent)
        workspace_settings.pack(fill="x", pady=(6, 0))
        ttk.Label(workspace_settings, text="Chia workspace N").pack(side="left")
        ttk.Spinbox(
            workspace_settings,
            from_=5,
            to=24,
            increment=1,
            textvariable=self.workspace_divisions,
            width=7,
        ).pack(side="right")

    def _build_circle_panel(self, parent):
        cg = ttk.Frame(parent)
        cg.pack(fill="x")
        for label, var, row, col in [
            ("Cx (mm)", self.circle_cx, 0, 0),
            ("Cy (mm)", self.circle_cy, 0, 2),
            ("Cz (mm)", self.circle_cz, 1, 0),
            ("Ban kinh (mm)", self.circle_radius, 1, 2),
            ("Thoi gian T (s)", self.circle_duration, 2, 0),
            ("So waypoint N", self.circle_n, 2, 2),
        ]:
            ttk.Label(cg, text=label).grid(row=row, column=col, padx=4, pady=4, sticky="w")
            ttk.Entry(cg, textvariable=var, width=10).grid(
                row=row, column=col + 1, padx=4, pady=4, sticky="ew"
            )
        cg.columnconfigure(1, weight=1)
        cg.columnconfigure(3, weight=1)

        btn_row = ttk.Frame(parent)
        btn_row.pack(fill="x", pady=(8, 0))
        ttk.Label(btn_row, text="Mat phang:").pack(side="left")
        ttk.Combobox(
            btn_row,
            textvariable=self.circle_plane,
            values=["XY", "XZ", "YZ"],
            state="readonly",
            width=6,
        ).pack(side="left", padx=6)
        ttk.Button(
            btn_row,
            text="Chay quy dao tron",
            style="Primary.TButton",
            command=self._execute_circle,
        ).pack(side="right", padx=(4, 0))
        ttk.Button(
            btn_row,
            text="Lap quy dao tron",
            command=self._plan_circle_from_ui,
        ).pack(side="right", padx=4)

    def _current_point(self):
        if self.node.feedback_xyz is not None:
            return self.node.feedback_xyz
        return self.last_target

    def _target_from_fields(self):
        return (
            float(self.x_mm.get()) / 1000.0,
            float(self.y_mm.get()) / 1000.0,
            float(self.z_mm.get()) / 1000.0,
        )

    def _plan(self, target, duration, count):
        start = self._current_point()
        actual_q = self.node.feedback_theta
        samples = self.solver.generate_joint_trajectory(
            p0=start,
            p1=target,
            duration=float(duration),
            n_waypoints=int(count),
            preferred_start=actual_q,
        )
        if actual_q is not None:
            offsets = tuple(actual_q[i] - samples[0]["q"][i] for i in range(3))
            for sample in samples:
                tau = sample["tau"]
                tau2 = tau * tau
                tau3 = tau2 * tau
                tau4 = tau3 * tau
                tau5 = tau4 * tau
                blend = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
                blend_dot = (
                    30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4
                ) / float(duration)
                sample["q"] = tuple(
                    sample["q"][i] + (1.0 - blend) * offsets[i]
                    for i in range(3)
                )
                sample["q_dot"] = tuple(
                    sample["q_dot"][i] - blend_dot * offsets[i]
                    for i in range(3)
                )

            dt = float(duration) / float(len(samples) - 1)
            for k, sample in enumerate(samples):
                left = max(0, k - 1)
                right = min(len(samples) - 1, k + 1)
                span = (right - left) * dt
                sample["q_ddot"] = tuple(
                    (samples[right]["q_dot"][i] - samples[left]["q_dot"][i])
                    / span
                    for i in range(3)
                )
        self.last_samples = samples
        self.last_target = target
        self._show_samples(samples)

        distance = math.dist(start, target)
        max_qd = max(abs(v) for sample in samples for v in sample["q_dot"])
        max_qdd = max(abs(v) for sample in samples for v in sample["q_ddot"])
        self.summary.set(
            f"Quang duong: {distance * 1000.0:.2f} mm | "
            f"v TB: {distance / float(duration) * 1000.0:.2f} mm/s"
        )
        self.status.set(
            f"Da lap N={len(samples)}, max |qd|={max_qd:.3f} rad/s, "
            f"max |qdd|={max_qdd:.3f} rad/s2"
        )
        return samples

    def _format_sample_row(
        self,
        sample,
        actual_xyz=None,
        actual_theta=None,
        actual_v_xyz=None,
        actual_q_dot=None,
    ):
        p_ref = sample["p"]
        q_ref = sample["q"]
        q_ref_deg = [math.degrees(value) for value in q_ref]

        p_dot_ref = sample.get("p_dot", (0.0, 0.0, 0.0))
        q_dot_ref = sample.get("q_dot", (0.0, 0.0, 0.0))

        v_ref = math.sqrt(sum(value * value for value in p_dot_ref)) * 1000.0
        qd_ref = max(abs(math.degrees(value)) for value in q_dot_ref)

        if actual_xyz is None:
            actual_xyz = sample.get("actual_xyz")

        if actual_theta is None:
            actual_theta = sample.get("actual_theta")

        if actual_v_xyz is None:
            actual_v_xyz = sample.get("actual_v_xyz")

        if actual_q_dot is None:
            actual_q_dot = sample.get("actual_q_dot")

        x_act = y_act = z_act = ""
        q1_act = q2_act = q3_act = ""
        v_act = ""
        qd_act = ""
        err_xyz = ""
        err_q = ""

        if actual_xyz is not None:
            x_act = f"{actual_xyz[0] * 1000.0:.2f}"
            y_act = f"{actual_xyz[1] * 1000.0:.2f}"
            z_act = f"{actual_xyz[2] * 1000.0:.2f}"

            err_xyz_value = math.sqrt(
                sum((actual_xyz[i] - p_ref[i]) ** 2 for i in range(3))
            ) * 1000.0
            err_xyz = f"{err_xyz_value:.2f}"

        if actual_theta is not None:
            q_act_deg = [math.degrees(value) for value in actual_theta]
            q1_act = f"{q_act_deg[0]:.2f}"
            q2_act = f"{q_act_deg[1]:.2f}"
            q3_act = f"{q_act_deg[2]:.2f}"

            err_q_value = max(
                abs(
                    math.degrees(
                        self.solver.normalize_angle(actual_theta[i] - q_ref[i])
                    )
                )
                for i in range(3)
            )
            err_q = f"{err_q_value:.2f}"

        if actual_v_xyz is not None:
            v_act = f"{actual_v_xyz * 1000.0:.2f}"

        if actual_q_dot is not None:
            qd_act_value = max(abs(math.degrees(value)) for value in actual_q_dot)
            qd_act = f"{qd_act_value:.2f}"

        return (
            sample["index"],
            f"{sample['t']:.3f}",
            f"{p_ref[0] * 1000.0:.2f}",
            x_act,
            f"{p_ref[1] * 1000.0:.2f}",
            y_act,
            f"{p_ref[2] * 1000.0:.2f}",
            z_act,
            f"{v_ref:.2f}",
            v_act,
            f"{q_ref_deg[0]:.2f}",
            q1_act,
            f"{q_ref_deg[1]:.2f}",
            q2_act,
            f"{q_ref_deg[2]:.2f}",
            q3_act,
            f"{qd_ref:.2f}",
            qd_act,
            err_xyz,
            err_q,
        )

    def _show_samples(self, samples):
        for item in self.table.get_children():
            self.table.delete(item)

        self.sample_row_ids = []

        for sample in samples:
            row_id = f"sample_{sample['index']}"
            self.sample_row_ids.append(row_id)

            self.table.insert(
                "",
                "end",
                iid=row_id,
                values=self._format_sample_row(sample),
            )

    def _start_execution_monitor(self, samples):
        if self.monitor_after_id is not None:
            self.root.after_cancel(self.monitor_after_id)
            self.monitor_after_id = None

        self.monitor_samples = list(samples)
        self.monitor_sample_times = [float(sample["t"]) for sample in samples]
        self.monitor_start_time = time.perf_counter()
        self.settle_count = 0

        self._monitor_execution_actual()

    def _monitor_execution_actual(self):
        if not self.monitor_samples or self.monitor_start_time is None:
            return

        elapsed = time.perf_counter() - self.monitor_start_time
        index = bisect.bisect_left(self.monitor_sample_times, elapsed)

        candidates = []
        if 0 <= index < len(self.monitor_samples):
            candidates.append(index)
        if 0 <= index - 1 < len(self.monitor_samples):
            candidates.append(index - 1)

        if candidates:
            nearest_index = min(
                candidates,
                key=lambda value: abs(self.monitor_sample_times[value] - elapsed),
            )

            sample = self.monitor_samples[nearest_index]
            row_id = f"sample_{sample['index']}"

            actual_xyz = self.node.feedback_xyz
            actual_theta = self.node.feedback_theta
            actual_v_xyz = self.node.feedback_xyz_speed
            actual_q_dot = self.node.feedback_theta_speed

            if actual_xyz is not None:
                sample["actual_xyz"] = actual_xyz
                sample["actual_v_xyz"] = actual_v_xyz

            if actual_theta is not None:
                sample["actual_theta"] = actual_theta
                sample["actual_q_dot"] = actual_q_dot

            if self.table.exists(row_id):
                self.table.item(
                    row_id,
                    values=self._format_sample_row(
                        sample,
                        actual_xyz=actual_xyz,
                        actual_theta=actual_theta,
                        actual_v_xyz=actual_v_xyz,
                        actual_q_dot=actual_q_dot,
                    ),
                )
                self.table.see(row_id)

        t_end = self.monitor_sample_times[-1]

        if elapsed <= t_end:
            # Phase 1 — trajectory dang chay
            self.monitor_after_id = self.root.after(100, self._monitor_execution_actual)
            return

        # Phase 2 — trajectory da het, kiem tra hoi tu
        actual_xyz = self.node.feedback_xyz
        final_p    = self.last_target
        e_mm       = None

        if actual_xyz is not None and final_p is not None:
            e_mm = math.dist(actual_xyz, final_p) * 1000.0
            if e_mm <= self.settle_tol_mm:
                self.settle_count += 1
            else:
                self.settle_count = 0

            if self.settle_count >= 5:
                self.status.set(
                    f"Hoan thanh — da hoi tu (e={e_mm:.2f} mm, "
                    f"t={elapsed:.1f}s / ke hoach {t_end:.1f}s)"
                )
                self.monitor_after_id = None
                return

        if elapsed <= t_end + self.settle_timeout_s:
            e_str = f"{e_mm:.1f} mm" if e_mm is not None else "?"
            remaining = int(t_end + self.settle_timeout_s - elapsed)
            self.status.set(
                f"Dang hoi tu... e={e_str}  (timeout con {remaining}s)"
            )
            self.monitor_after_id = self.root.after(100, self._monitor_execution_actual)
        else:
            e_str = f"{e_mm:.1f} mm" if e_mm is not None else "?"
            self.status.set(
                f"Timeout — chua hoi tu trong {self.settle_timeout_s:.0f}s "
                f"(e={e_str})"
            )
            self.monitor_after_id = None

    def _plan_from_fields(self):
        try:
            self._plan(
                self._target_from_fields(),
                float(self.duration.get()),
                int(self.waypoints.get()),
            )
        except (ValueError, DeltaIKError) as error:
            messagebox.showerror("Khong lap duoc quy dao", str(error))

    def _execute_from_fields(self):
        try:
            samples = self._plan(
                self._target_from_fields(),
                float(self.duration.get()),
                int(self.waypoints.get()),
            )
            self._publish(samples)
        except (ValueError, DeltaIKError) as error:
            messagebox.showerror("Khong chay duoc quy dao", str(error))

    def _publish(self, samples):
        self.trajectory_id += 1
        self.node.publish_trajectory(samples, self.trajectory_id)
        self._start_execution_monitor(samples)
        self.status.set(f"Da gui trajectory #{self.trajectory_id} den Gazebo")
    def _start_hold_jog(self, direction):
        self._cancel_hold_jog()
        self.held_jog_direction = direction
        self.jog_delay_id = self.root.after(250, self._begin_hold_jog)

    def _begin_hold_jog(self):
        self.jog_delay_id = None
        if self.held_jog_direction is None:
            return
        try:
            point = self._current_point()
            actual_q = self.node.feedback_theta
            model_q = self.solver.inverse_kinematics(
                *point,
                preferred=actual_q,
            )
            q = actual_q if actual_q is not None else model_q
            self.jog_stream_point = point
            self.jog_stream_q = q
            self.jog_stream_model_q = model_q
            self.jog_stream_active = True
            self._stream_hold_jog()
        except (ValueError, DeltaIKError) as error:
            self._cancel_hold_jog()
            messagebox.showerror("Jog ngoai workspace", str(error))

    def _stream_hold_jog(self):
        self.jog_after_id = None
        if not self.jog_stream_active or self.held_jog_direction is None:
            return
        try:
            duration = float(self.jog_time.get())
            step = float(self.step_mm.get()) / 1000.0
            if duration <= 0.0 or step <= 0.0:
                raise ValueError("Buoc va thoi gian jog phai lon hon 0.")

            direction = self.held_jog_direction
            speed = step / duration
            p_dot = tuple(axis * speed for axis in direction)
            point = self.jog_stream_point
            target = tuple(
                point[i] + p_dot[i] * self.jog_stream_period for i in range(3)
            )
            model_q = self.solver.inverse_kinematics(
                *target,
                preferred=self.jog_stream_model_q,
            )
            q = tuple(
                self.jog_stream_q[i]
                + self.solver.normalize_angle(
                    model_q[i] - self.jog_stream_model_q[i]
                )
                for i in range(3)
            )
            q_dot = tuple(
                (q[i] - self.jog_stream_q[i]) / self.jog_stream_period
                for i in range(3)
            )
            self.node.publish_joint_reference(q, q_dot)

            self.jog_stream_point = target
            self.jog_stream_q = q
            self.jog_stream_model_q = model_q
            self.last_target = target
            self.x_mm.set(round(target[0] * 1000.0, 3))
            self.y_mm.set(round(target[1] * 1000.0, 3))
            self.z_mm.set(round(target[2] * 1000.0, 3))
            self.status.set(f"Jog lien tuc: {speed * 1000.0:.2f} mm/s")
            self.jog_after_id = self.root.after(
                int(self.jog_stream_period * 1000.0),
                self._stream_hold_jog,
            )
        except (ValueError, DeltaIKError, ZeroDivisionError) as error:
            self._cancel_hold_jog(send_stop=True)
            messagebox.showerror("Jog ngoai workspace", str(error))

    def _stop_hold_jog(self, _event=None):
        direction = self.held_jog_direction
        was_click = self.jog_delay_id is not None and not self.jog_stream_active
        if was_click:
            self.root.after_cancel(self.jog_delay_id)
            self.jog_delay_id = None

        if self.jog_stream_active:
            self._cancel_hold_jog(send_stop=True)
        else:
            self._cancel_hold_jog()
            if was_click and direction is not None:
                self._jog(*direction)

    def _cancel_hold_jog(self, send_stop=False):
        if send_stop and self.jog_stream_q is not None:
            self.node.publish_joint_reference(self.jog_stream_q)
        self.held_jog_direction = None
        self.jog_stream_active = False
        if self.jog_delay_id is not None:
            self.root.after_cancel(self.jog_delay_id)
            self.jog_delay_id = None
        if self.jog_after_id is not None:
            self.root.after_cancel(self.jog_after_id)
            self.jog_after_id = None
        self.jog_stream_point = None
        self.jog_stream_q = None
        self.jog_stream_model_q = None

    def _jog(self, dx, dy, dz):
        try:
            start = self._current_point()
            step = float(self.step_mm.get()) / 1000.0
            target = (
                start[0] + dx * step,
                start[1] + dy * step,
                start[2] + dz * step,
            )
            self.x_mm.set(round(target[0] * 1000.0, 3))
            self.y_mm.set(round(target[1] * 1000.0, 3))
            self.z_mm.set(round(target[2] * 1000.0, 3))
            samples = self._plan(target, float(self.jog_time.get()), 31)
            self._publish(samples)
        except (ValueError, DeltaIKError) as error:
            self._cancel_hold_jog()
            messagebox.showerror("Jog ngoai workspace", str(error))

    def _go_home(self):
        try:
            target = (
                self.solver.g.home_x,
                self.solver.g.home_y,
                self.solver.g.home_z,
            )
            self.x_mm.set(target[0] * 1000.0)
            self.y_mm.set(target[1] * 1000.0)
            self.z_mm.set(target[2] * 1000.0)
            samples = self._plan(
                target,
                float(self.duration.get()),
                int(self.waypoints.get()),
            )
            samples[-1]["q"] = (0.0, 0.0, 0.0)
            samples[-1]["q_dot"] = (0.0, 0.0, 0.0)
            samples[-1]["q_ddot"] = (0.0, 0.0, 0.0)
            self._show_samples(samples)
            self._publish(samples)
        except (ValueError, DeltaIKError) as error:
            messagebox.showerror("Khong ve duoc HOME", str(error))

    def _run_workspace(self):
        if self.workspace_running:
            return
        self.workspace_running = True
        self.workspace_button.state(["disabled"])
        try:
            divisions = int(self.workspace_divisions.get())
        except (ValueError, tk.TclError):
            divisions = 12
        self.status.set(f"Dang chia workspace {divisions} x {divisions} x {divisions}...")
        threading.Thread(
            target=self._calculate_workspace,
            args=(divisions,),
            daemon=True,
        ).start()
        self.root.after(50, self._poll_workspace)

    def _calculate_workspace(self, divisions):
        try:
            mesh = calculate_workspace_surface(
                self.solver,
                scan_divisions=divisions,
            )
            self.workspace_results.put(("ok", mesh))
        except Exception as error:
            self.workspace_results.put(("error", str(error)))

    def _poll_workspace(self):
        try:
            result, value = self.workspace_results.get_nowait()
        except queue.Empty:
            if self.workspace_running:
                self.root.after(50, self._poll_workspace)
            return

        if result == "ok":
            self._show_workspace(value)
        else:
            self._workspace_failed(value)

    def _workspace_failed(self, error):
        self.workspace_running = False
        self.workspace_button.state(["!disabled"])
        self.status.set("Tinh workspace that bai")
        messagebox.showerror("Khong ve duoc workspace", error)

    def _show_workspace(self, mesh):
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        window = tk.Toplevel(self.root)
        window.title("Delta 4DOF Workspace")
        window.geometry("940x760")

        figure = Figure(figsize=(9, 7), dpi=100)
        axis = figure.add_subplot(111, projection="3d")
        axis.scatter(
            mesh.volume_x,
            mesh.volume_y,
            mesh.volume_z,
            c=mesh.volume_z,
            cmap="viridis",
            s=7,
            alpha=0.055,
            linewidths=0,
            depthshade=False,
            label="The tich workspace",
        )
        points = axis.scatter(
            mesh.x,
            mesh.y,
            mesh.z,
            c=mesh.z,
            cmap="viridis",
            s=2.5,
            alpha=0.34,
            linewidths=0,
            depthshade=False,
            label="Bien workspace",
        )
        path_mm = mesh.scan_path * 1000.0
        axis.plot(
            path_mm[:, 0],
            path_mm[:, 1],
            path_mm[:, 2],
            color="#d62728",
            linewidth=1.4,
            label="Quy dao Gazebo",
        )
        axis.scatter(
            [self.solver.g.home_x * 1000.0],
            [self.solver.g.home_y * 1000.0],
            [self.solver.g.home_z * 1000.0],
            color="#d62728",
            s=65,
            label="HOME (q1=q2=q3=0)",
        )
        axis.set_xlabel("X (mm)")
        axis.set_ylabel("Y (mm)")
        axis.set_zlabel("Z (mm)")
        axis.set_title(
            f"The tich workspace lien thong tu HOME - luoi {mesh.grid_step_mm:.0f} mm"
        )
        axis.set_box_aspect((1.0, 1.0, 0.55))
        axis.view_init(elev=24, azim=-55)
        axis.legend(loc="upper right")
        figure.colorbar(points, ax=axis, shrink=0.72, pad=0.08, label="Z (mm)")

        bounds = mesh.bounds_mm
        figure.text(
            0.02,
            0.02,
            (
                f"Bien hien thi: X [{bounds[0]:.0f}, {bounds[1]:.0f}] mm | "
                f"Y [{bounds[2]:.0f}, {bounds[3]:.0f}] mm | "
                f"Z [{bounds[4]:.0f}, {bounds[5]:.0f}] mm\n"
                "Bien phuong trinh (0.01 mm): "
                "X +/-333.65 | Y +/-315.12 | Z [-482.84, -199.10] mm"
            ),
            fontsize=9,
        )
        figure.tight_layout(rect=(0, 0.07, 1, 1))

        canvas = FigureCanvasTkAgg(figure, master=window)
        canvas.draw()
        canvas.get_tk_widget().pack(fill="both", expand=True)

        try:
            duration = self._execute_workspace_scan(mesh.scan_path)
        except (ValueError, DeltaIKError) as error:
            self._workspace_failed(str(error))
            return

        self.status.set(f"Dang quet workspace trong {duration:.1f} s")
        self.root.after(
            max(1, int(duration * 1000.0)),
            self._workspace_finished,
        )

    def _workspace_finished(self):
        self.workspace_running = False
        self.workspace_button.state(["!disabled"])
        self.status.set("Da quet xong workspace va ve HOME")

    def _execute_workspace_scan(self, scan_path):
        start = self._current_point()
        actual_q = self.node.feedback_theta
        home = tuple(float(v) for v in scan_path[0])
        transition = self.solver.generate_joint_trajectory(
            p0=start,
            p1=home,
            duration=3.0,
            n_waypoints=61,
            preferred_start=actual_q,
        )
        if actual_q is not None:
            offsets = tuple(
                actual_q[i] - transition[0]["q"][i] for i in range(3)
            )
            for sample in transition:
                tau = sample["tau"]
                blend = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
                sample["q"] = tuple(
                    sample["q"][i] + (1.0 - blend) * offsets[i]
                    for i in range(3)
                )

        samples = list(transition)
        samples[-1]["q"] = (0.0, 0.0, 0.0)
        time_value = samples[-1]["t"]
        previous_p = home
        previous_q = samples[-1]["q"]
        speed = 0.06
        max_spacing = 0.002

        for endpoint in scan_path[1:]:
            endpoint = tuple(float(v) for v in endpoint)
            distance = math.dist(previous_p, endpoint)
            segment_count = max(1, int(math.ceil(distance / max_spacing)))
            segment_time = max(distance / speed, 0.05)
            segment_p_dot = tuple(
                (endpoint[i] - previous_p[i]) / segment_time
                for i in range(3)
            )

            for step_index in range(1, segment_count + 1):
                ratio = step_index / segment_count
                p = tuple(
                    previous_p[i] + ratio * (endpoint[i] - previous_p[i])
                    for i in range(3)
                )
                q = self.solver.inverse_kinematics(
                    *p,
                    preferred=previous_q,
                )
                time_value += segment_time / segment_count
                samples.append(
                    {
                        "index": len(samples),
                        "t": time_value,
                        "tau": 0.0,
                        "p": p,
                        "p_dot": segment_p_dot,
                        "p_ddot": (0.0, 0.0, 0.0),
                        "q": q,
                        "q_dot": (0.0, 0.0, 0.0),
                        "q_ddot": (0.0, 0.0, 0.0),
                    }
                )
                previous_q = q
            previous_p = endpoint

        for index, sample in enumerate(samples):
            left = max(0, index - 1)
            right = min(len(samples) - 1, index + 1)
            dt = samples[right]["t"] - samples[left]["t"]
            if dt > 1e-9:
                sample["q_dot"] = tuple(
                    (samples[right]["q"][i] - samples[left]["q"][i]) / dt
                    for i in range(3)
                )
        for index, sample in enumerate(samples):
            left = max(0, index - 1)
            right = min(len(samples) - 1, index + 1)
            dt = samples[right]["t"] - samples[left]["t"]
            if dt > 1e-9:
                sample["q_ddot"] = tuple(
                    (
                        samples[right]["q_dot"][i]
                        - samples[left]["q_dot"][i]
                    )
                    / dt
                    for i in range(3)
                )

        samples[0]["q_dot"] = (0.0, 0.0, 0.0)
        samples[0]["q_ddot"] = (0.0, 0.0, 0.0)
        samples[-1]["q"] = (0.0, 0.0, 0.0)
        samples[-1]["q_dot"] = (0.0, 0.0, 0.0)
        samples[-1]["q_ddot"] = (0.0, 0.0, 0.0)
        self.last_samples = samples
        self.last_target = home
        self._publish(samples)
        return time_value

    def _plan_circle_waypoints(self, center_m, radius_m, plane, duration, n_waypoints, start_q=None):
        cx, cy, cz = center_m
        r = radius_m
        dt = duration / (n_waypoints - 1)
        samples = []
        prev_q = start_q

        for i in range(n_waypoints):
            tau = i / (n_waypoints - 1)
            tau2, tau3, tau4, tau5 = tau**2, tau**3, tau**4, tau**5
            blend      = 10.0*tau3 - 15.0*tau4 + 6.0*tau5
            blend_dot  = (30.0*tau2 - 60.0*tau3 + 30.0*tau4) / duration
            blend_ddot = (60.0*tau  - 180.0*tau2 + 120.0*tau3) / (duration**2)

            angle      = 2.0 * math.pi * blend
            angle_dot  = 2.0 * math.pi * blend_dot
            angle_ddot = 2.0 * math.pi * blend_ddot

            cos_a = math.cos(angle)
            sin_a = math.sin(angle)

            if plane == "XY":
                p = (cx + r*cos_a, cy + r*sin_a, cz)
                p_dot = (-r*angle_dot*sin_a, r*angle_dot*cos_a, 0.0)
                p_ddot = (
                    -r*(angle_ddot*sin_a + angle_dot**2*cos_a),
                    r*(angle_ddot*cos_a  - angle_dot**2*sin_a),
                    0.0,
                )
            elif plane == "XZ":
                p = (cx + r*cos_a, cy, cz + r*sin_a)
                p_dot = (-r*angle_dot*sin_a, 0.0, r*angle_dot*cos_a)
                p_ddot = (
                    -r*(angle_ddot*sin_a + angle_dot**2*cos_a),
                    0.0,
                    r*(angle_ddot*cos_a  - angle_dot**2*sin_a),
                )
            else:  # YZ
                p = (cx, cy + r*cos_a, cz + r*sin_a)
                p_dot = (0.0, -r*angle_dot*sin_a, r*angle_dot*cos_a)
                p_ddot = (
                    0.0,
                    -r*(angle_ddot*sin_a + angle_dot**2*cos_a),
                    r*(angle_ddot*cos_a  - angle_dot**2*sin_a),
                )

            q = self.solver.inverse_kinematics(*p, preferred=prev_q)
            prev_q = q

            samples.append({
                "index": i,
                "t": tau * duration,
                "tau": tau,
                "p": p,
                "p_dot": p_dot,
                "p_ddot": p_ddot,
                "q": q,
                "q_dot": (0.0, 0.0, 0.0),
                "q_ddot": (0.0, 0.0, 0.0),
            })

        for k in range(n_waypoints):
            lo = max(0, k - 1)
            hi = min(n_waypoints - 1, k + 1)
            span = (hi - lo) * dt
            samples[k]["q_dot"] = tuple(
                (samples[hi]["q"][j] - samples[lo]["q"][j]) / span for j in range(3)
            )
        for k in range(n_waypoints):
            lo = max(0, k - 1)
            hi = min(n_waypoints - 1, k + 1)
            span = (hi - lo) * dt
            samples[k]["q_ddot"] = tuple(
                (samples[hi]["q_dot"][j] - samples[lo]["q_dot"][j]) / span for j in range(3)
            )

        samples[0]["q_dot"]   = (0.0, 0.0, 0.0)
        samples[0]["q_ddot"]  = (0.0, 0.0, 0.0)
        samples[-1]["q_dot"]  = (0.0, 0.0, 0.0)
        samples[-1]["q_ddot"] = (0.0, 0.0, 0.0)
        return samples

    def _build_circle_trajectory(self):
        cx = float(self.circle_cx.get()) / 1000.0
        cy = float(self.circle_cy.get()) / 1000.0
        cz = float(self.circle_cz.get()) / 1000.0
        r  = float(self.circle_radius.get()) / 1000.0
        duration = float(self.circle_duration.get())
        n        = int(self.circle_n.get())
        plane    = self.circle_plane.get()

        if r <= 0.0:
            raise ValueError("Ban kinh phai > 0 mm")
        if n < 3:
            raise ValueError("So waypoint phai >= 3")
        if duration <= 0.0:
            raise ValueError("Thoi gian phai > 0 s")

        if plane == "XY":
            circle_start = (cx + r, cy, cz)
        elif plane == "XZ":
            circle_start = (cx + r, cy, cz)
        else:  # YZ
            circle_start = (cx, cy + r, cz)

        current  = self._current_point()
        actual_q = self.node.feedback_theta
        dist     = math.dist(current, circle_start)
        t_trans  = max(3.0, dist / 0.025)
        n_trans  = max(31, int(round(t_trans * n / duration)))

        transition = self.solver.generate_joint_trajectory(
            p0=current,
            p1=circle_start,
            duration=t_trans,
            n_waypoints=n_trans,
            preferred_start=actual_q,
        )

        if actual_q is not None:
            offsets = tuple(actual_q[i] - transition[0]["q"][i] for i in range(3))
            for sample in transition:
                tau = sample["tau"]
                tau2, tau3, tau4, tau5 = tau**2, tau**3, tau**4, tau**5
                blend     = 10.0*tau3 - 15.0*tau4 + 6.0*tau5
                blend_dot = (30.0*tau2 - 60.0*tau3 + 30.0*tau4) / t_trans
                sample["q"] = tuple(
                    sample["q"][i] + (1.0 - blend) * offsets[i] for i in range(3)
                )
                sample["q_dot"] = tuple(
                    sample["q_dot"][i] - blend_dot * offsets[i] for i in range(3)
                )

        circle_samples = self._plan_circle_waypoints(
            (cx, cy, cz), r, plane, duration, n, start_q=transition[-1]["q"]
        )

        t_off   = transition[-1]["t"]
        idx_off = len(transition)
        for k, s in enumerate(circle_samples):
            s["t"]    += t_off
            s["index"] = idx_off + k

        self.last_target = circle_start
        return list(transition) + circle_samples

    def _plan_circle_from_ui(self):
        try:
            samples = self._build_circle_trajectory()
            self.last_samples = samples
            self._show_samples(samples)
            r = float(self.circle_radius.get())
            T = float(self.circle_duration.get())
            self.status.set(
                f"Da lap: tron R={r:.0f}mm, T={T:.1f}s, tong {len(samples)} waypoint"
            )
            self.summary.set(f"Quy dao tron: R={r:.0f}mm, T={T:.1f}s")
        except (ValueError, DeltaIKError) as error:
            messagebox.showerror("Khong lap duoc quy dao tron", str(error))

    def _execute_circle(self):
        try:
            samples = self._build_circle_trajectory()
            self.last_samples = samples
            self._show_samples(samples)
            self._publish(samples)
            r     = float(self.circle_radius.get())
            T     = float(self.circle_duration.get())
            total = samples[-1]["t"]
            self.status.set(
                f"Da gui: tron R={r:.0f}mm, T_tron={T:.1f}s, tong={total:.1f}s"
            )
            self.summary.set(f"Quy dao tron: R={r:.0f}mm, T={T:.1f}s")
        except (ValueError, DeltaIKError) as error:
            messagebox.showerror("Khong chay duoc quy dao tron", str(error))

    def _export_csv(self):
        if not self.last_samples:
            messagebox.showwarning("Chua co du lieu", "Hay lap quy dao truoc.")
            return
        output_dir = Path.home() / "Downloads"
        output_dir.mkdir(parents=True, exist_ok=True)
        path = output_dir / f"delta_trajectory_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow([
                "index", "t_s",
                "x_ref_mm", "x_act_mm", "y_ref_mm", "y_act_mm", "z_ref_mm", "z_act_mm",
                "v_ref_mm/s", "v_act_mm/s",
                "q1_ref_deg", "q1_act_deg", "q2_ref_deg", "q2_act_deg", "q3_ref_deg", "q3_act_deg",
                "qd1_ref_deg/s", "qd1_act_deg/s", "qd2_ref_deg/s", "qd2_act_deg/s",
                "qd3_ref_deg/s", "qd3_act_deg/s",
                "e_xyz_mm", "e_q_deg",
            ])
            for sample in self.last_samples:
                p   = sample["p"]
                q   = sample["q"]
                qd  = sample.get("q_dot", (0.0, 0.0, 0.0))
                pd  = sample.get("p_dot", (0.0, 0.0, 0.0))
                v_ref = math.sqrt(sum(v * v for v in pd)) * 1000.0

                axyz  = sample.get("actual_xyz")
                ath   = sample.get("actual_theta")
                av    = sample.get("actual_v_xyz")
                aqd   = sample.get("actual_q_dot")

                def mm(v):   return f"{v * 1000.0:.4f}"
                def deg(v):  return f"{math.degrees(v):.4f}"
                def f4(v):   return f"{v:.4f}"

                x_act = mm(axyz[0]) if axyz else ""
                y_act = mm(axyz[1]) if axyz else ""
                z_act = mm(axyz[2]) if axyz else ""
                v_act = f4(av * 1000.0) if av is not None else ""

                q1a = deg(ath[0]) if ath else ""
                q2a = deg(ath[1]) if ath else ""
                q3a = deg(ath[2]) if ath else ""

                qd1a = deg(aqd[0]) if aqd else ""
                qd2a = deg(aqd[1]) if aqd else ""
                qd3a = deg(aqd[2]) if aqd else ""

                e_xyz = ""
                e_q   = ""
                if axyz:
                    e_xyz = f4(math.sqrt(sum((axyz[i] - p[i]) ** 2 for i in range(3))) * 1000.0)
                if ath:
                    e_q = f4(max(
                        abs(math.degrees(self.solver.normalize_angle(ath[i] - q[i])))
                        for i in range(3)
                    ))

                writer.writerow([
                    sample["index"], f4(sample["t"]),
                    mm(p[0]), x_act, mm(p[1]), y_act, mm(p[2]), z_act,
                    f4(v_ref), v_act,
                    deg(q[0]), q1a, deg(q[1]), q2a, deg(q[2]), q3a,
                    deg(qd[0]), qd1a, deg(qd[1]), qd2a, deg(qd[2]), qd3a,
                    e_xyz, e_q,
                ])
        self.status.set(f"Da xuat CSV: {path}")

    def _spin_ros(self):
        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.0)
            self.root.after(20, self._spin_ros)

    def _refresh_feedback(self):
        xyz = self.node.feedback_xyz
        theta = self.node.feedback_theta

        if xyz is not None:
            v_xyz = self.node.feedback_xyz_speed * 1000.0

            text = (
                f"Feedback XYZ: {xyz[0] * 1000.0:.2f}, "
                f"{xyz[1] * 1000.0:.2f}, {xyz[2] * 1000.0:.2f} mm"
                f" | v: {v_xyz:.2f} mm/s"
            )

            if theta is not None:
                q_text = ", ".join(f"{math.degrees(v):.2f}" for v in theta)
                qd_text = ", ".join(
                    f"{math.degrees(v):.2f}"
                    for v in self.node.feedback_theta_speed
                )
                text += f" | q: {q_text} deg | qd: {qd_text} deg/s"

            self.feedback.set(text)

        self.root.after(100, self._refresh_feedback)

def main(args=None):
    rclpy.init(args=args)
    node = DeltaControlNode()
    root = tk.Tk()
    app = DeltaControlApp(root, node)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
