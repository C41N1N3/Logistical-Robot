"""Unit tests for WarehouseGraph shortest-path routing and turn classification."""

import math
import os

from logistic_navigation.graph_router import classify_turn, WarehouseGraph


def test_classify_turn_directions():
    assert classify_turn(0.0, 0.0) == 'FOLLOW'
    assert classify_turn(0.0, math.pi / 2.0) == 'LEFT'
    assert classify_turn(0.0, -math.pi / 2.0) == 'RIGHT'
    assert classify_turn(0.0, math.pi) == 'UTURN'
    assert classify_turn(math.pi / 2.0, 0.0) == 'RIGHT'
    assert classify_turn(-math.pi / 2.0, 0.0) == 'LEFT'


def test_template_yaml_route_home_to_rack():
    yaml_path = os.path.join(
        os.path.dirname(__file__), '..', 'config', 'warehouse_graph.yaml'
    )
    graph = WarehouseGraph.from_yaml(yaml_path)

    res = graph.compute_route('HOME', 'R1_C2')
    assert res.found
    assert res.path_nodes == ['HOME', 'J1', 'J2', 'R1_C2']
    assert res.turn_actions == ['FOLLOW', 'LEFT', 'FOLLOW']
    assert abs(res.total_distance - 6.0) < 1e-6


def test_route_between_rack_and_dropoff():
    yaml_path = os.path.join(
        os.path.dirname(__file__), '..', 'config', 'warehouse_graph.yaml'
    )
    graph = WarehouseGraph.from_yaml(yaml_path)

    res = graph.compute_route('R1_C2', 'DROP_A')
    assert res.found
    assert res.path_nodes == ['R1_C2', 'J2', 'J1', 'J3', 'DROP_A']
    assert res.turn_actions == ['FOLLOW', 'FOLLOW', 'LEFT', 'FOLLOW']


def test_route_same_node_and_unknown_nodes():
    graph = WarehouseGraph()
    graph.add_node('A', 0.0, 0.0)
    graph.add_node('B', 1.0, 0.0)
    graph.add_node('ISLAND', 5.0, 5.0)
    graph.add_edge('A', 'B')

    same = graph.compute_route('A', 'A')
    assert same.found
    assert same.path_nodes == ['A']
    assert same.turn_actions == []

    missing = graph.compute_route('A', 'NOPE')
    assert not missing.found

    unreachable = graph.compute_route('A', 'ISLAND')
    assert not unreachable.found


def test_turn_override_and_initial_heading():
    graph = WarehouseGraph.from_dict({
        'nodes': {
            'S': {'x': 0.0, 'y': 0.0, 'neighbors': ['J']},
            'J': {'x': 2.0, 'y': 0.0, 'neighbors': ['S', 'T']},
            'T': {'x': 2.0, 'y': 2.0, 'neighbors': ['J']},
        },
        'turn_overrides': [
            {'prev': 'S', 'curr': 'J', 'next': 'T', 'action': 'RIGHT'}
        ],
    })

    # Facing West (pi rad) while target edge J is East (0 rad) -> UTURN at start
    res = graph.compute_route('S', 'T', initial_heading_rad=math.pi)
    assert res.found
    assert res.path_nodes == ['S', 'J', 'T']
    assert res.turn_actions == ['UTURN', 'RIGHT']
