# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
from physica_autonomy.fsm import Event as E
from physica_autonomy.fsm import State as S
from physica_autonomy.fsm import StateMachine, TRANSITIONS


def test_nine_states():
    assert len(S) == 9


def test_every_state_reachable_and_leavable():
    targets = set(TRANSITIONS.values())
    sources = {s for s, _ in TRANSITIONS}
    assert set(S) == targets | {S.IDLE}
    assert set(S) == sources


def test_happy_navigation_path():
    m = StateMachine()
    for ev, st in [(E.GOAL_RECEIVED, S.PLANNING), (E.PLAN_OK, S.NAVIGATING),
                   (E.PATH_DONE, S.GOAL_REACHED)]:
        assert m.fire(ev)
        assert m.state == st


def test_blocked_then_replan_then_recovery():
    m = StateMachine()
    m.fire(E.GOAL_RECEIVED)
    m.fire(E.PLAN_OK)
    assert m.fire(E.PATH_BLOCKED) and m.state == S.AVOIDING_OBSTACLE
    assert m.fire(E.CLEARED) and m.state == S.PLANNING
    assert m.fire(E.PLAN_FAILED) and m.state == S.RECOVERING
    assert m.fire(E.RECOVERY_FAILED) and m.state == S.IDLE


def test_estop_from_anywhere_and_only_cleared_by_reset():
    for s in S:
        m = StateMachine()
        m.state = s
        assert m.fire(E.ESTOP)
        assert m.state == S.EMERGENCY_STOP
    m = StateMachine()
    m.fire(E.ESTOP)
    assert not m.fire(E.GOAL_RECEIVED)   # goals refused while e-stopped
    assert not m.fire(E.CANCEL)
    assert m.fire(E.ESTOP_CLEARED) and m.state == S.IDLE


def test_invalid_event_is_rejected_without_state_change():
    m = StateMachine()
    assert not m.fire(E.PATH_DONE)
    assert m.state == S.IDLE
    assert m.history == []


def test_follow_target_cycle():
    m = StateMachine()
    m.fire(E.FOLLOW_REQUESTED)
    assert m.state == S.SEARCHING
    m.fire(E.TARGET_SEEN)
    assert m.state == S.TRACKING_TARGET
    m.fire(E.TARGET_LOST)
    assert m.state == S.SEARCHING
    m.fire(E.CANCEL)
    assert m.state == S.IDLE


def test_callback_invoked():
    seen = []
    m = StateMachine(lambda a, e, b: seen.append((a, e, b)))
    m.fire(E.GOAL_RECEIVED)
    assert seen == [(S.IDLE, E.GOAL_RECEIVED, S.PLANNING)]
