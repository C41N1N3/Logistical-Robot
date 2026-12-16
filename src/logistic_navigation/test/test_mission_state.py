"""Unit tests for LegNavigator and MissionProgressTracker."""

from logistic_navigation.mission_state import LegNavigator, MissionProgressTracker


def test_leg_navigator_full_traversal_with_turn_and_debounce():
    nav = LegNavigator(
        path_nodes=['HOME', 'J1', 'J2', 'R1_C2'],
        turn_actions=['FOLLOW', 'LEFT', 'FOLLOW'],
        arrival_debounce_sec=0.8,
    )

    assert nav.current_node == 'HOME'
    assert nav.start(now_sec=0.0) == 'FOLLOW'
    assert not nav.completed

    # Reach J1 -> command LEFT and enter waiting_turn_done
    out1 = nav.handle_event('INTERSECTION', now_sec=3.0)
    assert out1.arrived_node == 'J1'
    assert out1.command_to_send == 'LEFT'
    assert not out1.leg_completed
    assert nav.waiting_turn_done

    # Duplicate intersection while turning should be ignored
    dup = nav.handle_event('INTERSECTION', now_sec=3.2)
    assert dup.arrived_node is None
    assert dup.command_to_send is None

    # Turn finishes
    done = nav.handle_event('TURN_DONE', now_sec=5.0)
    assert done.command_to_send is None
    assert not nav.waiting_turn_done

    # Immediate event right after TURN_DONE within debounce is ignored
    too_soon = nav.handle_event('INTERSECTION', now_sec=5.3)
    assert too_soon.arrived_node is None

    # Reach J2 -> command FOLLOW
    out2 = nav.handle_event('INTERSECTION', now_sec=7.0)
    assert out2.arrived_node == 'J2'
    assert out2.command_to_send == 'FOLLOW'
    assert not out2.leg_completed

    # Simultaneous COLUMN_MARKER + INTERSECTION at destination -> only counts once
    out3 = nav.handle_event('COLUMN_MARKER', now_sec=10.0)
    assert out3.arrived_node == 'R1_C2'
    assert out3.command_to_send == 'STOP'
    assert out3.leg_completed
    assert nav.completed

    # Extra event after completion does not advance further
    extra = nav.handle_event('INTERSECTION', now_sec=10.05)
    assert extra.leg_completed
    assert extra.arrived_node is None


def test_leg_navigator_single_node_already_at_target():
    nav = LegNavigator(path_nodes=['HOME'], turn_actions=[])
    assert nav.completed
    assert nav.leg_progress == 1.0
    assert nav.start() == 'STOP'


def test_mission_progress_and_safety_pause():
    tracker = MissionProgressTracker(initial_node='HOME')
    tracker.set_phase('NAVIGATING_PICKUP', 0.5)
    assert tracker.current_state == 'NAVIGATING_PICKUP'
    assert abs(tracker.progress_pct - 20.0) < 1e-6

    # Safety STOP overrides reported state to WAITING_SAFETY without losing progress
    assert tracker.update_safety_state('STOP')
    assert tracker.current_state == 'WAITING_SAFETY'
    assert abs(tracker.progress_pct - 20.0) < 1e-6

    # Warning or Clear resumes previous mission state
    assert tracker.update_safety_state('WARNING')
    assert tracker.current_state == 'NAVIGATING_PICKUP'

    tracker.set_phase('LIFTING', 1.0)
    assert abs(tracker.progress_pct - 50.0) < 1e-6

    tracker.set_phase('NAVIGATING_DROPOFF', 0.5)
    assert abs(tracker.progress_pct - 70.0) < 1e-6

    tracker.set_phase('LOWERING', 1.0)
    assert abs(tracker.progress_pct - 100.0) < 1e-6
