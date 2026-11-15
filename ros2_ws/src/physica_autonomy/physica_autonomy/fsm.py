# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Autonomy finite-state machine: 9 states, explicit transition table, no ROS dependency."""

from enum import Enum
from typing import Callable, List, Optional, Tuple


class State(str, Enum):
    IDLE = 'IDLE'
    PLANNING = 'PLANNING'
    NAVIGATING = 'NAVIGATING'
    AVOIDING_OBSTACLE = 'AVOIDING_OBSTACLE'
    RECOVERING = 'RECOVERING'
    SEARCHING = 'SEARCHING'
    TRACKING_TARGET = 'TRACKING_TARGET'
    GOAL_REACHED = 'GOAL_REACHED'
    EMERGENCY_STOP = 'EMERGENCY_STOP'


class Event(str, Enum):
    GOAL_RECEIVED = 'GOAL_RECEIVED'
    PLAN_OK = 'PLAN_OK'
    PLAN_FAILED = 'PLAN_FAILED'
    PATH_DONE = 'PATH_DONE'
    PATH_FAILED = 'PATH_FAILED'
    PATH_BLOCKED = 'PATH_BLOCKED'
    CLEARED = 'CLEARED'
    RECOVERY_DONE = 'RECOVERY_DONE'
    RECOVERY_FAILED = 'RECOVERY_FAILED'
    FOLLOW_REQUESTED = 'FOLLOW_REQUESTED'
    TARGET_SEEN = 'TARGET_SEEN'
    TARGET_LOST = 'TARGET_LOST'
    CANCEL = 'CANCEL'
    ESTOP = 'ESTOP'
    ESTOP_CLEARED = 'ESTOP_CLEARED'


S, E = State, Event
_RESTING = (S.IDLE, S.GOAL_REACHED)
_NAV = (S.PLANNING, S.NAVIGATING, S.AVOIDING_OBSTACLE, S.RECOVERING)
_FOLLOW = (S.SEARCHING, S.TRACKING_TARGET)

TRANSITIONS = {}
for s in _RESTING + _NAV + _FOLLOW:
    TRANSITIONS[(s, E.GOAL_RECEIVED)] = S.PLANNING      # new goal preempts anything
    TRANSITIONS[(s, E.FOLLOW_REQUESTED)] = S.SEARCHING
    TRANSITIONS[(s, E.CANCEL)] = S.IDLE
for s in list(S):
    TRANSITIONS[(s, E.ESTOP)] = S.EMERGENCY_STOP
TRANSITIONS.update({
    (S.PLANNING, E.PLAN_OK): S.NAVIGATING,
    (S.PLANNING, E.PLAN_FAILED): S.RECOVERING,
    (S.NAVIGATING, E.PATH_DONE): S.GOAL_REACHED,
    (S.NAVIGATING, E.PATH_BLOCKED): S.AVOIDING_OBSTACLE,
    (S.NAVIGATING, E.PATH_FAILED): S.RECOVERING,
    (S.AVOIDING_OBSTACLE, E.CLEARED): S.PLANNING,
    (S.RECOVERING, E.RECOVERY_DONE): S.PLANNING,
    (S.RECOVERING, E.RECOVERY_FAILED): S.IDLE,
    (S.SEARCHING, E.TARGET_SEEN): S.TRACKING_TARGET,
    (S.TRACKING_TARGET, E.TARGET_LOST): S.SEARCHING,
    (S.EMERGENCY_STOP, E.ESTOP_CLEARED): S.IDLE,
})


class StateMachine:

    def __init__(self, on_transition: Optional[Callable[[State, Event, State], None]] = None):
        self.state = State.IDLE
        self.history: List[Tuple[State, Event, State]] = []
        self._on_transition = on_transition

    def can(self, event: Event) -> bool:
        return (self.state, event) in TRANSITIONS

    def fire(self, event: Event) -> bool:
        """Apply event; returns False (state unchanged) if not allowed in the current state."""
        nxt = TRANSITIONS.get((self.state, event))
        if nxt is None:
            return False
        prev = self.state
        self.state = nxt
        self.history.append((prev, event, nxt))
        if len(self.history) > 200:
            self.history.pop(0)
        if self._on_transition:
            self._on_transition(prev, event, nxt)
        return True
