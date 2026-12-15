"""Warehouse graph representation, shortest-path routing, and turn-action generation."""

from dataclasses import dataclass, field
import heapq
import math
from typing import Dict, List, Optional, Tuple

import yaml


VALID_TURN_ACTIONS = ('FOLLOW', 'LEFT', 'RIGHT', 'UTURN', 'STOP')


def normalize_angle(angle_rad: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def classify_turn(in_heading_rad: float, out_heading_rad: float) -> str:
    """Classify the turn from incoming heading to outgoing heading in ENU frame."""
    delta = normalize_angle(out_heading_rad - in_heading_rad)
    quarter_pi = math.pi / 4.0
    three_quarter_pi = 3.0 * math.pi / 4.0

    if abs(delta) < quarter_pi:
        return 'FOLLOW'
    if quarter_pi <= delta <= three_quarter_pi:
        return 'LEFT'
    if -three_quarter_pi <= delta <= -quarter_pi:
        return 'RIGHT'
    return 'UTURN'


@dataclass
class GraphNode:
    """Single node in the warehouse navigation graph."""

    node_id: str
    x: float
    y: float
    node_type: str = 'junction'


@dataclass
class RouteResult:
    """Result returned by WarehouseGraph.compute_route."""

    found: bool
    path_nodes: List[str] = field(default_factory=list)
    turn_actions: List[str] = field(default_factory=list)
    total_distance: float = 0.0
    message: str = ''


class WarehouseGraph:
    """Directed/undirected weighted graph for warehouse route planning."""

    def __init__(self) -> None:
        self.nodes: Dict[str, GraphNode] = {}
        self.edges: Dict[str, Dict[str, float]] = {}
        self.turn_overrides: Dict[Tuple[str, str, str], str] = {}

    def add_node(
        self, node_id: str, x: float, y: float, node_type: str = 'junction'
    ) -> None:
        """Register a node in the graph."""
        self.nodes[node_id] = GraphNode(
            node_id=node_id, x=float(x), y=float(y), node_type=node_type
        )
        self.edges.setdefault(node_id, {})

    def add_edge(
        self,
        src: str,
        dst: str,
        cost: Optional[float] = None,
        bidirectional: bool = True,
    ) -> None:
        """Add an edge between two existing nodes."""
        if src not in self.nodes or dst not in self.nodes:
            raise ValueError(f'Cannot add edge {src} -> {dst}: unknown node')

        if cost is None:
            n1 = self.nodes[src]
            n2 = self.nodes[dst]
            cost = math.hypot(n2.x - n1.x, n2.y - n1.y)

        self.edges[src][dst] = float(cost)
        if bidirectional:
            self.edges[dst][src] = float(cost)

    def add_turn_override(
        self, prev_node: str, curr_node: str, next_node: str, action: str
    ) -> None:
        """Override the geometric turn classification for a specific 3-node sequence."""
        normalized = action.strip().upper()
        if normalized not in VALID_TURN_ACTIONS:
            raise ValueError(f'Invalid turn action override: {action}')
        self.turn_overrides[(prev_node, curr_node, next_node)] = normalized

    @classmethod
    def from_dict(cls, data: dict) -> 'WarehouseGraph':
        """Build a WarehouseGraph from a parsed YAML/dict structure."""
        graph = cls()
        directed = bool(data.get('directed', False))

        raw_nodes = data.get('nodes', {})
        for node_id, info in raw_nodes.items():
            graph.add_node(
                node_id=str(node_id),
                x=float(info.get('x', 0.0)),
                y=float(info.get('y', 0.0)),
                node_type=str(info.get('type', 'junction')),
            )

        for node_id, info in raw_nodes.items():
            for neighbor in info.get('neighbors', []):
                if isinstance(neighbor, dict):
                    dst = str(neighbor['id'])
                    cost = neighbor.get('cost', None)
                    bidir = bool(neighbor.get('bidirectional', not directed))
                else:
                    dst = str(neighbor)
                    cost = None
                    bidir = not directed
                graph.add_edge(str(node_id), dst, cost=cost, bidirectional=bidir)

        for edge in data.get('edges', []):
            src = str(edge['from'])
            dst = str(edge['to'])
            cost = edge.get('cost', None)
            bidir = bool(edge.get('bidirectional', not directed))
            graph.add_edge(src, dst, cost=cost, bidirectional=bidir)

        for item in data.get('turn_overrides', []):
            graph.add_turn_override(
                prev_node=str(item['prev']),
                curr_node=str(item['curr']),
                next_node=str(item['next']),
                action=str(item['action']),
            )

        return graph

    @classmethod
    def from_yaml(cls, yaml_path: str) -> 'WarehouseGraph':
        """Load a WarehouseGraph from a YAML file path."""
        with open(yaml_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        return cls.from_dict(data)

    def _edge_heading(self, src: str, dst: str) -> float:
        n1 = self.nodes[src]
        n2 = self.nodes[dst]
        return math.atan2(n2.y - n1.y, n2.x - n1.x)

    def compute_route(
        self,
        start_node: str,
        target_node: str,
        initial_heading_rad: Optional[float] = None,
    ) -> RouteResult:
        """Compute shortest path via Dijkstra and derive turn actions."""
        if start_node not in self.nodes:
            return RouteResult(
                found=False, message=f'Unknown start_node: "{start_node}"'
            )
        if target_node not in self.nodes:
            return RouteResult(
                found=False, message=f'Unknown target_node: "{target_node}"'
            )
        if start_node == target_node:
            return RouteResult(
                found=True,
                path_nodes=[start_node],
                turn_actions=[],
                total_distance=0.0,
                message='Already at target node',
            )

        dist: Dict[str, float] = {start_node: 0.0}
        prev: Dict[str, Optional[str]] = {start_node: None}
        pq: List[Tuple[float, str]] = [(0.0, start_node)]
        visited = set()

        while pq:
            curr_dist, u = heapq.heappop(pq)
            if u in visited:
                continue
            visited.add(u)

            if u == target_node:
                break

            for v, weight in self.edges.get(u, {}).items():
                if v in visited:
                    continue
                alt = curr_dist + weight
                if alt < dist.get(v, float('inf')):
                    dist[v] = alt
                    prev[v] = u
                    heapq.heappush(pq, (alt, v))

        if target_node not in dist:
            return RouteResult(
                found=False,
                message=f'No path found from "{start_node}" to "{target_node}"',
            )

        path: List[str] = []
        cursor: Optional[str] = target_node
        while cursor is not None:
            path.append(cursor)
            cursor = prev[cursor]
        path.reverse()

        turn_actions: List[str] = []
        first_heading = self._edge_heading(path[0], path[1])
        if initial_heading_rad is not None:
            turn_actions.append(classify_turn(initial_heading_rad, first_heading))
        else:
            turn_actions.append('FOLLOW')

        for i in range(1, len(path) - 1):
            p_node, c_node, n_node = path[i - 1], path[i], path[i + 1]
            override = self.turn_overrides.get((p_node, c_node, n_node))
            if override is not None:
                turn_actions.append(override)
            else:
                in_h = self._edge_heading(p_node, c_node)
                out_h = self._edge_heading(c_node, n_node)
                turn_actions.append(classify_turn(in_h, out_h))

        return RouteResult(
            found=True,
            path_nodes=path,
            turn_actions=turn_actions,
            total_distance=dist[target_node],
            message='Route found',
        )
