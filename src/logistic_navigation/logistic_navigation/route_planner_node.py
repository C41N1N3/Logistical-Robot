"""ROS 2 Service Server /get_route for warehouse graph shortest-path routing."""

import math
import os
from typing import Optional

from ament_index_python.packages import get_package_share_directory
from logistic_interfaces.srv import GetRoute
from logistic_navigation.graph_router import WarehouseGraph
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class RoutePlannerNode(Node):
    """Serve shortest-path routes and turn actions via /get_route."""

    def __init__(self) -> None:
        super().__init__('route_planner')

        default_graph = os.path.join(
            get_package_share_directory('logistic_navigation'),
            'config',
            'warehouse_graph.yaml',
        )

        self.declare_parameter('service_name', '/get_route')
        self.declare_parameter('graph_file', default_graph)
        self.declare_parameter('use_initial_heading', False)
        self.declare_parameter('initial_heading_deg', 0.0)

        service_name = str(self.get_parameter('service_name').value)
        graph_file = str(self.get_parameter('graph_file').value)
        self._use_initial_heading = bool(
            self.get_parameter('use_initial_heading').value
        )
        self._initial_heading_rad: Optional[float] = (
            math.radians(float(self.get_parameter('initial_heading_deg').value))
            if self._use_initial_heading
            else None
        )

        self._graph = WarehouseGraph.from_yaml(graph_file)
        self._srv = self.create_service(GetRoute, service_name, self._handle_get_route)

        self.get_logger().info(
            f'RoutePlannerNode active | service={service_name} | '
            f'nodes={len(self._graph.nodes)} | graph={graph_file}'
        )

    def _handle_get_route(
        self, request: GetRoute.Request, response: GetRoute.Response
    ) -> GetRoute.Response:
        result = self._graph.compute_route(
            start_node=request.start_node.strip(),
            target_node=request.target_node.strip(),
            initial_heading_rad=self._initial_heading_rad,
        )

        response.found = result.found
        response.path_nodes = result.path_nodes
        response.turn_actions = result.turn_actions

        if result.found:
            self.get_logger().info(
                f'Route {request.start_node} -> {request.target_node}: '
                f'nodes={result.path_nodes}, turns={result.turn_actions}'
            )
        else:
            self.get_logger().warn(
                f'Route {request.start_node} -> {request.target_node} failed: '
                f'{result.message}'
            )
        return response


def main(args=None) -> None:
    """Entry point for route_planner node."""
    rclpy.init(args=args)
    node = RoutePlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
