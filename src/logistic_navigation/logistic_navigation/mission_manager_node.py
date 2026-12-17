"""ROS 2 Action Server /execute_mission coordinating routing, control, lift, and safety."""

from queue import Empty, Queue
import threading
import time
from typing import Optional, Tuple

from logistic_interfaces.action import ExecuteMission
from logistic_interfaces.srv import GetRoute
from logistic_navigation.mission_state import LegNavigator, MissionProgressTracker
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class MissionManagerNode(Node):
    """Coordinate pickup-and-dropoff logistics missions via ExecuteMission action."""

    def __init__(self) -> None:
        super().__init__('mission_manager')

        # 1. Declare runtime parameters
        self.declare_parameter('action_name', '/execute_mission')
        self.declare_parameter('route_service_name', '/get_route')
        self.declare_parameter('lift_service_name', '/set_lift')
        self.declare_parameter('turn_cmd_topic', '/nav/turn_command')
        self.declare_parameter('line_event_topic', '/line_follower/event')
        self.declare_parameter('safety_state_topic', '/safety/state')
        self.declare_parameter('home_node', 'HOME')
        self.declare_parameter('return_home', False)
        self.declare_parameter('arrival_debounce_sec', 0.8)
        self.declare_parameter('service_timeout_sec', 5.0)
        self.declare_parameter('lift_timeout_sec', 10.0)
        self.declare_parameter('segment_timeout_sec', 45.0)
        self.declare_parameter('feedback_rate_hz', 5.0)

        self._load_params()

        # 2. Internal state
        self._cb_group = ReentrantCallbackGroup()
        self._mission_lock = threading.Lock()
        self._mission_active = False
        self._current_node = self._home_node
        self._safety_state = 'CLEAR'
        self._event_queue: Queue = Queue()

        # 3. Publishers, subscribers, and service clients
        turn_cmd_topic = str(self.get_parameter('turn_cmd_topic').value)
        line_event_topic = str(self.get_parameter('line_event_topic').value)
        safety_state_topic = str(self.get_parameter('safety_state_topic').value)
        route_srv_name = str(self.get_parameter('route_service_name').value)
        lift_srv_name = str(self.get_parameter('lift_service_name').value)
        action_name = str(self.get_parameter('action_name').value)

        self._turn_pub = self.create_publisher(String, turn_cmd_topic, 10)

        self.create_subscription(
            String,
            line_event_topic,
            self._line_event_cb,
            20,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String,
            safety_state_topic,
            self._safety_state_cb,
            10,
            callback_group=self._cb_group,
        )

        self._route_client = self.create_client(
            GetRoute, route_srv_name, callback_group=self._cb_group
        )
        self._lift_client = self.create_client(
            SetBool, lift_srv_name, callback_group=self._cb_group
        )

        # 4. Action server
        self._action_server = ActionServer(
            self,
            ExecuteMission,
            action_name,
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f'MissionManagerNode active | action={action_name} | '
            f'route_srv={route_srv_name} | lift_srv={lift_srv_name} | '
            f'home={self._home_node}'
        )

    def _load_params(self) -> None:
        self._home_node = str(self.get_parameter('home_node').value)
        self._return_home = bool(self.get_parameter('return_home').value)
        self._arrival_debounce_sec = float(
            self.get_parameter('arrival_debounce_sec').value
        )
        self._service_timeout_sec = float(
            self.get_parameter('service_timeout_sec').value
        )
        self._lift_timeout_sec = float(self.get_parameter('lift_timeout_sec').value)
        self._segment_timeout_sec = float(
            self.get_parameter('segment_timeout_sec').value
        )
        self._feedback_rate_hz = max(
            1.0, float(self.get_parameter('feedback_rate_hz').value)
        )

    def _line_event_cb(self, msg: String) -> None:
        self._event_queue.put((msg.data.strip().upper(), time.monotonic()))

    def _safety_state_cb(self, msg: String) -> None:
        self._safety_state = msg.data.strip().upper()

    def _publish_turn_cmd(self, command: str) -> None:
        msg = String()
        msg.data = command
        self._turn_pub.publish(msg)
        self.get_logger().info(f'Published turn command: {command}')

    def _flush_event_queue(self) -> None:
        while not self._event_queue.empty():
            try:
                self._event_queue.get_nowait()
            except Empty:
                break

    def _goal_cb(self, goal_request: ExecuteMission.Goal) -> GoalResponse:
        with self._mission_lock:
            if self._mission_active:
                self.get_logger().warn('Rejecting goal: another mission is active')
                return GoalResponse.REJECT
        if not goal_request.pickup_node.strip() or not goal_request.dropoff_node.strip():
            self.get_logger().warn('Rejecting goal: empty pickup_node or dropoff_node')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        self.get_logger().info('Cancel request received for active mission')
        return CancelResponse.ACCEPT

    def _call_get_route(
        self, start_node: str, target_node: str
    ) -> Tuple[bool, GetRoute.Response, str]:
        if not self._route_client.wait_for_service(
            timeout_sec=self._service_timeout_sec
        ):
            return False, GetRoute.Response(), 'Route service /get_route unavailable'

        req = GetRoute.Request()
        req.start_node = start_node
        req.target_node = target_node
        future = self._route_client.call_async(req)

        deadline = time.monotonic() + self._service_timeout_sec
        while not future.done() and time.monotonic() < deadline and rclpy.ok():
            time.sleep(0.02)

        if not future.done():
            return (
                False,
                GetRoute.Response(),
                f'Timed out requesting route {start_node} -> {target_node}',
            )

        resp = future.result()
        if resp is None or not resp.found:
            return (
                False,
                GetRoute.Response(),
                f'No route found from {start_node} to {target_node}',
            )
        return True, resp, ''

    def _call_set_lift(self, lift_up: bool) -> Tuple[bool, str]:
        if not self._lift_client.wait_for_service(
            timeout_sec=self._service_timeout_sec
        ):
            return False, 'Lift service /set_lift unavailable'

        req = SetBool.Request()
        req.data = lift_up
        future = self._lift_client.call_async(req)

        deadline = time.monotonic() + self._lift_timeout_sec
        while not future.done() and time.monotonic() < deadline and rclpy.ok():
            time.sleep(0.05)

        if not future.done():
            return False, 'Timed out waiting for /set_lift completion'

        resp = future.result()
        if resp is None:
            return False, 'Null response from /set_lift'
        return bool(resp.success), str(resp.message)

    def _publish_feedback(
        self, goal_handle, tracker: MissionProgressTracker
    ) -> None:
        fb = ExecuteMission.Feedback()
        fb.current_node = tracker.current_node
        fb.current_state = tracker.current_state
        fb.progress_pct = float(tracker.progress_pct)
        goal_handle.publish_feedback(fb)

    def _execute_leg(
        self,
        goal_handle,
        tracker: MissionProgressTracker,
        phase_name: str,
        route: GetRoute.Response,
    ) -> Tuple[bool, bool, str]:
        """Navigate one route leg; returns (success, was_canceled, error_msg)."""
        navigator = LegNavigator(
            path_nodes=list(route.path_nodes),
            turn_actions=list(route.turn_actions),
            arrival_debounce_sec=self._arrival_debounce_sec,
        )

        tracker.current_node = navigator.current_node
        tracker.set_phase(phase_name, navigator.leg_progress)
        self._publish_feedback(goal_handle, tracker)

        if navigator.completed:
            return True, False, ''

        self._flush_event_queue()
        initial_cmd = navigator.start(now_sec=time.monotonic())
        if initial_cmd:
            self._publish_turn_cmd(initial_cmd)

        feedback_period = 1.0 / self._feedback_rate_hz
        last_feedback_time = time.monotonic()
        active_elapsed = 0.0
        last_tick = time.monotonic()

        while rclpy.ok() and not navigator.completed:
            if goal_handle.is_cancel_requested:
                self._publish_turn_cmd('STOP')
                return False, True, 'Mission canceled by client'

            now = time.monotonic()
            dt = now - last_tick
            last_tick = now

            tracker.update_safety_state(self._safety_state)
            if tracker.safety_paused:
                # Pause segment timeout while safety_monitor holds the robot
                self._flush_event_queue_non_arrival()
            else:
                active_elapsed += dt
                if active_elapsed > self._segment_timeout_sec:
                    self._publish_turn_cmd('STOP')
                    return (
                        False,
                        False,
                        f'Navigation timeout waiting at node {navigator.current_node}',
                    )

            try:
                event_name, event_time = self._event_queue.get(timeout=0.05)
                if event_name == 'LINE_LOST':
                    self.get_logger().warn(
                        f'Line lost reported near node {navigator.current_node}'
                    )
                else:
                    outcome = navigator.handle_event(event_name, event_time)
                    if outcome.arrived_node is not None:
                        tracker.current_node = outcome.arrived_node
                        self._current_node = outcome.arrived_node
                        active_elapsed = 0.0
                    if outcome.command_to_send is not None:
                        self._publish_turn_cmd(outcome.command_to_send)
                    tracker.set_phase(phase_name, navigator.leg_progress)
            except Empty:
                pass

            if (now - last_feedback_time) >= feedback_period:
                self._publish_feedback(goal_handle, tracker)
                last_feedback_time = now

        tracker.set_phase(phase_name, 1.0)
        self._publish_feedback(goal_handle, tracker)
        return True, False, ''

    def _flush_event_queue_non_arrival(self) -> None:
        """Keep safety pauses clean without discarding pending turn completions."""
        # Currently safety_monitor freezes /cmd_vel, so camera events shouldn't advance.
        pass

    def _build_result(
        self, success: bool, message: str, start_time: float
    ) -> ExecuteMission.Result:
        res = ExecuteMission.Result()
        res.success = success
        res.message = message
        res.elapsed_sec = float(time.monotonic() - start_time)
        return res

    def _execute_cb(self, goal_handle) -> ExecuteMission.Result:
        with self._mission_lock:
            self._mission_active = True

        start_time = time.monotonic()
        pickup_node = goal_handle.request.pickup_node.strip()
        dropoff_node = goal_handle.request.dropoff_node.strip()
        tracker = MissionProgressTracker(initial_node=self._current_node)

        self.get_logger().info(
            f'Starting ExecuteMission: start={self._current_node}, '
            f'pickup={pickup_node}, dropoff={dropoff_node}'
        )

        try:
            # 1. Plan routes upfront so invalid nodes fail fast
            ok, pickup_route, err = self._call_get_route(self._current_node, pickup_node)
            if not ok:
                goal_handle.abort()
                return self._build_result(False, err, start_time)

            ok, dropoff_route, err = self._call_get_route(pickup_node, dropoff_node)
            if not ok:
                goal_handle.abort()
                return self._build_result(False, err, start_time)

            home_route: Optional[GetRoute.Response] = None
            if self._return_home and dropoff_node != self._home_node:
                ok, home_route, err = self._call_get_route(
                    dropoff_node, self._home_node
                )
                if not ok:
                    goal_handle.abort()
                    return self._build_result(False, err, start_time)

            # 2. Navigate to pickup node
            ok, canceled, err = self._execute_leg(
                goal_handle, tracker, 'NAVIGATING_PICKUP', pickup_route
            )
            if canceled:
                goal_handle.canceled()
                return self._build_result(False, err, start_time)
            if not ok:
                goal_handle.abort()
                return self._build_result(False, err, start_time)

            # 3. Lift payload
            tracker.set_phase('LIFTING', 0.2)
            self._publish_feedback(goal_handle, tracker)
            ok, lift_msg = self._call_set_lift(True)
            if not ok:
                goal_handle.abort()
                return self._build_result(False, f'Lifting failed: {lift_msg}', start_time)
            tracker.set_phase('LIFTING', 1.0)
            self._publish_feedback(goal_handle, tracker)

            # 4. Navigate to dropoff node
            # If leaving pickup along the same edge we arrived on (dead-end rack), U-turn first
            if (
                len(pickup_route.path_nodes) >= 2
                and len(dropoff_route.path_nodes) >= 2
                and len(dropoff_route.turn_actions) >= 1
                and pickup_route.path_nodes[-2] == dropoff_route.path_nodes[1]
            ):
                dropoff_route.turn_actions[0] = 'UTURN'

            ok, canceled, err = self._execute_leg(
                goal_handle, tracker, 'NAVIGATING_DROPOFF', dropoff_route
            )
            if canceled:
                goal_handle.canceled()
                return self._build_result(False, err, start_time)
            if not ok:
                goal_handle.abort()
                return self._build_result(False, err, start_time)

            # 5. Lower payload
            tracker.set_phase('LOWERING', 0.2)
            self._publish_feedback(goal_handle, tracker)
            ok, lift_msg = self._call_set_lift(False)
            if not ok:
                goal_handle.abort()
                return self._build_result(False, f'Lowering failed: {lift_msg}', start_time)
            tracker.set_phase('LOWERING', 1.0)
            self._publish_feedback(goal_handle, tracker)

            # 6. Optional return to HOME
            if home_route is not None:
                ok, canceled, err = self._execute_leg(
                    goal_handle, tracker, 'NAVIGATING_DROPOFF', home_route
                )
                if canceled:
                    goal_handle.canceled()
                    return self._build_result(False, err, start_time)
                if not ok:
                    goal_handle.abort()
                    return self._build_result(False, err, start_time)

            tracker.set_phase('DONE', 1.0)
            self._publish_feedback(goal_handle, tracker)
            goal_handle.succeed()
            return self._build_result(
                True,
                f'Mission completed: {pickup_node} -> {dropoff_node}',
                start_time,
            )
        finally:
            self._publish_turn_cmd('STOP')
            with self._mission_lock:
                self._mission_active = False


def main(args=None) -> None:
    """Entry point for mission_manager node."""
    rclpy.init(args=args)
    node = MissionManagerNode()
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
