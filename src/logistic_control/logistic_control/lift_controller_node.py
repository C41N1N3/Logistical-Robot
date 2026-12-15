"""Service Server /set_lift for controlling the robot's prismatic lift platform."""

import threading
import time
from typing import Optional

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool


class LiftControllerNode(Node):
    """Control prismatic lift joint via /set_lift (std_srvs/SetBool) service."""

    def __init__(self) -> None:
        super().__init__('lift_controller')

        # 1. Declare parameters
        self.declare_parameter('service_name', '/set_lift')
        self.declare_parameter('lift_cmd_topic', '/lift_joint/cmd_pos')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('lift_joint_name', 'lift_joint')
        self.declare_parameter('lift_state_topic', '/lift/state')
        self.declare_parameter('lift_position_topic', '/lift/position')
        self.declare_parameter('up_position', 0.15)
        self.declare_parameter('down_position', 0.0)
        self.declare_parameter('lift_speed', 0.10)  # meters per second
        self.declare_parameter('position_tolerance', 0.005)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('wait_for_completion', True)
        self.declare_parameter('move_timeout_sec', 5.0)
        self.declare_parameter('joint_state_timeout_sec', 1.0)

        self._load_params()
        self.add_on_set_parameters_callback(self._on_param_update)

        # 2. Internal state
        self._lock = threading.Lock()
        self._commanded_pos: float = self._down_position
        self._target_pos: float = self._down_position
        self._measured_pos: Optional[float] = None
        self._last_joint_state_time: Optional[float] = None
        self._state: str = 'DOWN'

        # 3. Callback group for concurrent service + timer + subscription handling
        self._cb_group = ReentrantCallbackGroup()

        service_name = str(self.get_parameter('service_name').value)
        lift_cmd_topic = str(self.get_parameter('lift_cmd_topic').value)
        joint_states_topic = str(self.get_parameter('joint_states_topic').value)
        lift_state_topic = str(self.get_parameter('lift_state_topic').value)
        lift_position_topic = str(self.get_parameter('lift_position_topic').value)

        # 4. ROS interfaces
        self._srv = self.create_service(
            SetBool, service_name, self._handle_set_lift, callback_group=self._cb_group
        )
        self.create_subscription(
            JointState,
            joint_states_topic,
            self._joint_states_cb,
            10,
            callback_group=self._cb_group,
        )
        self._cmd_pub = self.create_publisher(Float64, lift_cmd_topic, 10)
        self._state_pub = self.create_publisher(String, lift_state_topic, 10)
        self._pos_pub = self.create_publisher(Float64, lift_position_topic, 10)

        # 5. Periodic actuator update timer
        period = 1.0 / max(self._control_rate_hz, 1.0)
        self._timer = self.create_timer(
            period, self._control_loop, callback_group=self._cb_group
        )

        self.get_logger().info(
            f'LiftControllerNode active | service={service_name} | '
            f'cmd={lift_cmd_topic} | range=[{self._down_position:.3f}, {self._up_position:.3f}] m'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _load_params(self) -> None:
        self._lift_joint_name = str(self.get_parameter('lift_joint_name').value)
        self._up_position = float(self.get_parameter('up_position').value)
        self._down_position = float(self.get_parameter('down_position').value)
        self._lift_speed = max(0.01, float(self.get_parameter('lift_speed').value))
        self._position_tolerance = max(
            1e-4, float(self.get_parameter('position_tolerance').value)
        )
        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._wait_for_completion = bool(self.get_parameter('wait_for_completion').value)
        self._move_timeout_sec = max(
            0.5, float(self.get_parameter('move_timeout_sec').value)
        )
        self._joint_state_timeout_sec = max(
            0.1, float(self.get_parameter('joint_state_timeout_sec').value)
        )

    def _on_param_update(self, params) -> SetParametersResult:
        for param in params:
            if param.name == 'up_position':
                self._up_position = float(param.value)
            elif param.name == 'down_position':
                self._down_position = float(param.value)
            elif param.name == 'lift_speed':
                self._lift_speed = max(0.01, float(param.value))
            elif param.name == 'position_tolerance':
                self._position_tolerance = max(1e-4, float(param.value))
            elif param.name == 'wait_for_completion':
                self._wait_for_completion = bool(param.value)
            elif param.name == 'move_timeout_sec':
                self._move_timeout_sec = max(0.5, float(param.value))
        return SetParametersResult(successful=True)

    def _joint_states_cb(self, msg: JointState) -> None:
        if self._lift_joint_name not in msg.name:
            return
        idx = msg.name.index(self._lift_joint_name)
        if idx < len(msg.position):
            with self._lock:
                self._measured_pos = float(msg.position[idx])
                self._last_joint_state_time = self._now_sec()

    def _get_effective_position(self, now: float) -> float:
        """Use /joint_states feedback if fresh; otherwise fall back to simulated ramp."""
        if (
            self._measured_pos is not None
            and self._last_joint_state_time is not None
            and (now - self._last_joint_state_time) <= self._joint_state_timeout_sec
        ):
            return self._measured_pos
        return self._commanded_pos

    def _control_loop(self) -> None:
        dt = 1.0 / max(self._control_rate_hz, 1.0)
        max_step = self._lift_speed * dt
        now = self._now_sec()

        with self._lock:
            diff = self._target_pos - self._commanded_pos
            if abs(diff) <= max_step:
                self._commanded_pos = self._target_pos
            else:
                self._commanded_pos += max_step if diff > 0.0 else -max_step

            current_pos = self._get_effective_position(now)
            err = self._target_pos - current_pos

            if abs(err) <= self._position_tolerance:
                if abs(self._target_pos - self._up_position) <= self._position_tolerance:
                    self._state = 'UP'
                else:
                    self._state = 'DOWN'
            elif err > 0.0:
                self._state = 'MOVING_UP'
            else:
                self._state = 'MOVING_DOWN'

            cmd_pos = self._commanded_pos
            state_str = self._state

        cmd_msg = Float64()
        cmd_msg.data = float(cmd_pos)
        self._cmd_pub.publish(cmd_msg)

        pos_msg = Float64()
        pos_msg.data = float(current_pos)
        self._pos_pub.publish(pos_msg)

        state_msg = String()
        state_msg.data = state_str
        self._state_pub.publish(state_msg)

    def _handle_set_lift(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        target = self._up_position if request.data else self._down_position
        action_label = 'UP' if request.data else 'DOWN'

        with self._lock:
            self._target_pos = target
            current = self._get_effective_position(self._now_sec())

        self.get_logger().info(
            f'/set_lift called: {action_label} (target={target:.3f} m, current={current:.3f} m)'
        )

        if not self._wait_for_completion:
            response.success = True
            response.message = f'Lift command accepted: moving {action_label} to {target:.3f} m'
            return response

        deadline = time.monotonic() + self._move_timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            with self._lock:
                pos = self._get_effective_position(self._now_sec())
                # Abort wait if another request superseded target
                if abs(self._target_pos - target) > self._position_tolerance:
                    response.success = False
                    response.message = 'Lift request preempted by a newer /set_lift command'
                    return response
            if abs(pos - target) <= self._position_tolerance:
                response.success = True
                response.message = f'Lift reached {action_label} position ({pos:.3f} m)'
                self.get_logger().info(response.message)
                return response
            time.sleep(0.05)

        with self._lock:
            final_pos = self._get_effective_position(self._now_sec())
        response.success = False
        response.message = (
            f'Lift timed out moving {action_label} '
            f'(target={target:.3f} m, current={final_pos:.3f} m)'
        )
        self.get_logger().warn(response.message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LiftControllerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
