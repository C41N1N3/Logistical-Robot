"""Pure-Python mission progress and leg-navigation state machine."""

from dataclasses import dataclass
from typing import List, Optional


TURN_MANEUVERS = ('LEFT', 'RIGHT', 'UTURN')
ARRIVAL_EVENTS = ('INTERSECTION', 'COLUMN_MARKER')


@dataclass
class StepOutcome:
    """Result of processing a line-follower event during a navigation leg."""

    command_to_send: Optional[str] = None
    arrived_node: Optional[str] = None
    leg_completed: bool = False


class LegNavigator:
    """Step through path_nodes and turn_actions using line-follower events."""

    def __init__(
        self,
        path_nodes: List[str],
        turn_actions: List[str],
        arrival_debounce_sec: float = 0.8,
    ) -> None:
        if not path_nodes:
            raise ValueError('path_nodes must contain at least one node')

        self.path_nodes = list(path_nodes)
        self.turn_actions = [a.strip().upper() for a in turn_actions]
        self.arrival_debounce_sec = max(0.0, float(arrival_debounce_sec))

        self.current_index: int = 0
        self.completed: bool = len(self.path_nodes) <= 1
        self.waiting_turn_done: bool = False
        self._last_arrival_time: Optional[float] = None

    @property
    def current_node(self) -> str:
        """Return the most recently reached node ID."""
        return self.path_nodes[self.current_index]

    @property
    def total_segments(self) -> int:
        """Return total edge transitions in this leg."""
        return max(0, len(self.path_nodes) - 1)

    @property
    def leg_progress(self) -> float:
        """Return completion ratio in [0.0, 1.0]."""
        if self.completed or self.total_segments == 0:
            return 1.0
        return float(self.current_index) / float(self.total_segments)

    def start(self, now_sec: Optional[float] = None) -> Optional[str]:
        """Return the initial command to begin traversing this leg."""
        if self.completed:
            return 'STOP'

        self._last_arrival_time = now_sec
        cmd = self.turn_actions[0] if self.turn_actions else 'FOLLOW'
        if cmd in TURN_MANEUVERS:
            self.waiting_turn_done = True
        return cmd

    def handle_event(self, event_name: str, now_sec: float) -> StepOutcome:
        """Process a /line_follower/event string and return any outgoing command."""
        if self.completed:
            return StepOutcome(leg_completed=True)

        event = event_name.strip().upper()

        if self.waiting_turn_done:
            if event == 'TURN_DONE':
                self.waiting_turn_done = False
                self._last_arrival_time = now_sec
            return StepOutcome()

        if event not in ARRIVAL_EVENTS:
            return StepOutcome()

        if (
            self._last_arrival_time is not None
            and (now_sec - self._last_arrival_time) < self.arrival_debounce_sec
        ):
            return StepOutcome()

        self.current_index += 1
        self._last_arrival_time = now_sec
        reached = self.path_nodes[self.current_index]

        if self.current_index >= len(self.path_nodes) - 1:
            self.completed = True
            return StepOutcome(
                command_to_send='STOP',
                arrived_node=reached,
                leg_completed=True,
            )

        next_cmd = (
            self.turn_actions[self.current_index]
            if self.current_index < len(self.turn_actions)
            else 'FOLLOW'
        )
        if next_cmd in TURN_MANEUVERS:
            self.waiting_turn_done = True

        return StepOutcome(
            command_to_send=next_cmd,
            arrived_node=reached,
            leg_completed=False,
        )


class MissionProgressTracker:
    """Track overall ExecuteMission state, safety pause, and progress_pct."""

    def __init__(self, initial_node: str = 'HOME') -> None:
        self.current_node: str = initial_node
        self.base_state: str = 'NAVIGATING_PICKUP'
        self.safety_paused: bool = False
        self.progress_pct: float = 0.0

    @property
    def current_state(self) -> str:
        """Return WAITING_SAFETY when paused by safety, else the active mission state."""
        if self.safety_paused:
            return 'WAITING_SAFETY'
        return self.base_state

    def set_phase(self, state: str, leg_ratio: float = 0.0) -> None:
        """Update the mission phase and compute normalized progress percentage."""
        self.base_state = state
        ratio = max(0.0, min(1.0, float(leg_ratio)))

        if state == 'NAVIGATING_PICKUP':
            self.progress_pct = 40.0 * ratio
        elif state == 'LIFTING':
            self.progress_pct = 45.0 + 5.0 * ratio
        elif state == 'NAVIGATING_DROPOFF':
            self.progress_pct = 50.0 + 40.0 * ratio
        elif state == 'LOWERING':
            self.progress_pct = 95.0 + 5.0 * ratio
        elif state == 'DONE':
            self.progress_pct = 100.0

    def update_safety_state(self, safety_state: str) -> bool:
        """Update safety pause state; returns True if pause status changed."""
        paused = safety_state.strip().upper() == 'STOP'
        changed = paused != self.safety_paused
        self.safety_paused = paused
        return changed
