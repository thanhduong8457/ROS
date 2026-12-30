"""ROS interface of the graphical control panel.

Import only after ``ros_bootstrap.prepare_ros_python_environment`` has run.
"""

from __future__ import annotations

import time

from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from my_delta_robot.msg import (
    CartesianJog,
    LinearSpeedXYZ,
    Posicionxyz,
    VmaxAmax,
)
from status_protocol import (
    StatusKind,
    is_rejected_jog,
    is_rejected_line,
    parse_drawing_status,
    parse_motion_status,
)
from ui_config import (
    DEFAULT_AMAX,
    DEFAULT_VMAX,
    HOME_TCP_MM,
    JOG_DIRECTIONS,
    JOINT_STATE_TIMEOUT_SEC,
    SHAPES_BY_KEY,
    jog_message_command,
    shape_message_type,
)


class RobotControlNode(Node):
    """ROS interface and small state cache used by the Tkinter application."""

    def __init__(self) -> None:
        super().__init__("gui_user_interface_node")
        self.motion_limits_pub = self.create_publisher(VmaxAmax, "set_vmax_amax", 10)
        self.shape_pub = self.create_publisher(Posicionxyz, "set_current_point", 10)
        self.segment_pub = self.create_publisher(LinearSpeedXYZ, "input_ls_final", 10)
        self.jog_pub = self.create_publisher(
            CartesianJog, "input_cartesian_jog", 10
        )
        # main_node publishes at up to 1 kHz; keep only the latest sample so the
        # displayed position does not lag behind a backlog.
        self.create_subscription(JointState, "joint_states", self._on_joint_state, 1)
        self.create_subscription(String, "status_delta", self._on_motion_status, 10)
        self.create_subscription(String, "drawing_status", self._on_drawing_status, 10)

        # bringup.launch.py passes the limits it gives main_node, so the panel does
        # not replace them with its own defaults on the first command.
        self.initial_vmax = float(
            self.declare_parameter("max_velocity_mm_s", DEFAULT_VMAX).value
        )
        self.initial_amax = float(
            self.declare_parameter("max_acceleration_mm_s2", DEFAULT_AMAX).value
        )

        self.tcp_mm = HOME_TCP_MM
        self.has_joint_state = False
        self.last_joint_update = 0.0
        self.active_command: str | None = None
        self.pending_manual_target: tuple[float, float, float] | None = None
        self.events: list[tuple[str, str]] = []

    def _on_joint_state(self, msg: JointState) -> None:
        try:
            indices = [msg.name.index(name) for name in ("act_x", "act_y", "act_z")]
            self.tcp_mm = tuple(float(msg.position[index]) * 1000.0 for index in indices)
        except (ValueError, IndexError):
            return
        self.has_joint_state = True
        self.last_joint_update = time.monotonic()

    @property
    def is_jogging(self) -> bool:
        return (self.active_command or "").startswith("jog:")

    def _on_motion_status(self, msg: String) -> None:
        kind = parse_motion_status(msg.data)
        if kind is StatusKind.UNKNOWN:
            self.events.append(("warning", f"Ignored motion status: {msg.data}"))
            return
        if kind is StatusKind.REJECTED:
            self._on_motion_rejected(msg.data)
            return

        failed = kind is StatusKind.FAILED
        # Shapes finish through /drawing_status; only their failures show here.
        if self.active_command == "manual" or self.is_jogging:
            self.reset_command_tracking()
        elif not failed:
            return
        self.events.append(("error" if failed else "success", msg.data))

    def _on_motion_rejected(self, status: str) -> None:
        """Release the panel if its own command was the one refused."""
        is_own_move = self.pending_manual_target is not None and is_rejected_line(
            status, self.pending_manual_target
        )
        if is_own_move or (self.is_jogging and is_rejected_jog(status)):
            self.reset_command_tracking()
            self.events.append(("error", status))
        else:
            self.events.append(("warning", status))

    def _on_drawing_status(self, msg: String) -> None:
        status = parse_drawing_status(msg.data)
        if status.kind is StatusKind.UNKNOWN:
            self.events.append(("warning", f"Ignored drawing status: {msg.data}"))
            return

        if status.kind is StatusKind.STARTED:
            if self.active_command is None:
                self.active_command = "shape:external"
            self.events.append(("info", msg.data))
            return

        if (self.active_command or "").startswith("shape:"):
            expected_shape = self.active_command.partition(":")[2]
            if expected_shape not in ("external", status.shape):
                self.events.append(
                    (
                        "warning",
                        f"Ignored {status.shape} status while waiting for "
                        f"{expected_shape}",
                    )
                )
                return
            self.reset_command_tracking()
        level = "error" if status.kind is StatusKind.FAILED else "success"
        self.events.append((level, msg.data))

    def connection_state(self) -> tuple[bool, str]:
        missing = []
        if self.motion_limits_pub.get_subscription_count() == 0:
            missing.append("main_node")
        if self.shape_pub.get_subscription_count() == 0:
            missing.append("draw_node")
        if self.segment_pub.get_subscription_count() == 0 and "main_node" not in missing:
            missing.append("main_node")
        if self.jog_pub.get_subscription_count() == 0 and "main_node" not in missing:
            missing.append("main_node")
        if missing:
            return False, "Waiting for " + ", ".join(dict.fromkeys(missing))
        return True, "ROS connected"

    def joint_state_age(self) -> float | None:
        if not self.has_joint_state:
            return None
        return max(0.0, time.monotonic() - self.last_joint_update)

    def has_fresh_joint_state(
        self, timeout_sec: float = JOINT_STATE_TIMEOUT_SEC
    ) -> bool:
        age = self.joint_state_age()
        return age is not None and age <= timeout_sec

    def joint_state_description(self) -> str:
        age = self.joint_state_age()
        if age is None:
            return "waiting for TCP position"
        if age > JOINT_STATE_TIMEOUT_SEC:
            return f"TCP position stale ({age:.1f}s)"
        return "TCP live"

    def begin_command(
        self,
        command: str,
        manual_target: tuple[float, float, float] | None = None,
    ) -> None:
        self.active_command = command
        self.pending_manual_target = manual_target

    def reset_command_tracking(self) -> None:
        """Clear only this UI's bookkeeping; this does not cancel robot motion."""
        self.active_command = None
        self.pending_manual_target = None

    def publish_motion_limits(self, vmax: float, amax: float) -> None:
        msg = VmaxAmax()
        msg.vmax = vmax
        msg.amax = amax
        self.motion_limits_pub.publish(msg)

    def publish_shape(self, shape_key: str) -> None:
        shape = SHAPES_BY_KEY[shape_key]
        msg = Posicionxyz()
        msg.type = shape_message_type(shape, Posicionxyz)
        self.shape_pub.publish(msg)
        self.events.append(("info", f"Requested {shape.label.lower()}"))

    def publish_move(self, target_mm: tuple[float, float, float]) -> None:
        msg = LinearSpeedXYZ()
        msg.xo, msg.yo, msg.zo = self.tcp_mm
        msg.xf, msg.yf, msg.zf = target_mm
        msg.gripper = 0
        self.segment_pub.publish(msg)
        self.events.append(
            (
                "info",
                f"Move to X={target_mm[0]:.1f}, Y={target_mm[1]:.1f}, "
                f"Z={target_mm[2]:.1f} mm",
            )
        )

    def publish_jog(self, direction_key: str, speed_mm_s: float) -> None:
        direction = JOG_DIRECTIONS[direction_key]
        msg = CartesianJog()
        msg.command = jog_message_command(direction, CartesianJog)
        msg.speed_mm_s = speed_mm_s
        self.jog_pub.publish(msg)

    def publish_jog_stop(self) -> None:
        msg = CartesianJog()
        msg.command = CartesianJog.STOP
        msg.speed_mm_s = 0.0
        self.jog_pub.publish(msg)

    def drain_events(self) -> list[tuple[str, str]]:
        events, self.events = self.events, []
        return events
