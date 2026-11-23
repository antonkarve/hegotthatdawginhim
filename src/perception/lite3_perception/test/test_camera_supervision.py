"""Side-camera driver supervision state machine (spec 5), no ROS."""

import pytest

from lite3_perception.core.camera_supervision import (
    Action, DriverWatch, State)


def make():
    return DriverWatch(startup_s=5.0, stale_s=2.0, kill_timeout_s=1.0,
                       backoff_s=[1.0, 4.0], device_retry_s=3.0)


def test_starts_at_once_and_runs_on_first_frame():
    w = make()
    assert w.step(0.0, True, False, None).action is Action.START
    assert w.state is State.STARTING
    s = w.step(0.5, True, True, 0.4)
    assert w.state is State.RUNNING and w.publishing
    assert [e.text for e in s.events] == ['driver publishing']


def test_silent_driver_is_stopped_then_killed_then_restarted():
    w = make()
    w.step(0.0, True, False, None)
    w.step(0.5, True, True, 0.4)
    assert w.step(2.3, True, True, 0.4).action is Action.NONE
    s = w.step(2.5, True, True, 0.4)            # 2.1 s without a frame
    assert s.action is Action.STOP and s.events[0].error
    assert w.step(3.0, True, True, 0.4).action is Action.NONE
    assert w.step(3.6, True, True, 0.4).action is Action.KILL
    w.step(3.7, True, False, 0.4)               # exited
    assert w.state is State.IDLE
    assert w.step(4.5, True, False, 0.4).action is Action.NONE
    assert w.step(4.8, True, False, 0.4).action is Action.START   # +1.0 s
    s = w.step(5.0, True, True, 4.9)
    assert [e.text for e in s.events] == ['driver publishing again']
    assert w.starts == 2 and w.failures == 0


def test_frame_from_before_the_restart_does_not_count():
    w = make()
    w.step(0.0, True, False, None)
    w.step(0.5, True, True, 0.4)
    w.step(2.5, True, True, 0.4)                # stop
    w.step(2.6, True, False, 0.4)               # exited; restart at 3.6
    w.step(3.6, True, False, 0.4)
    w.step(4.0, True, True, 0.4)
    assert w.state is State.STARTING


def test_no_first_frame_restarts_after_startup_s():
    w = make()
    w.step(0.0, True, False, None)
    assert w.step(5.0, True, True, None).action is Action.NONE
    s = w.step(5.1, True, True, None)
    assert s.action is Action.STOP
    assert 'after start' in s.events[0].text


def test_exit_backs_off_and_grows():
    w = make()
    w.step(0.0, True, False, None)
    s = w.step(0.2, True, False, None)          # exited at once
    assert 'restart in 1 s' in s.events[0].text
    assert w.step(1.1, True, False, None).action is Action.NONE
    assert w.step(1.2, True, False, None).action is Action.START
    s = w.step(1.3, True, False, None)
    assert 'restart in 4 s' in s.events[0].text
    w.step(5.3, True, False, None)
    s = w.step(5.4, True, False, None)          # backoff stays at the last
    assert 'restart in 4 s' in s.events[0].text


def test_device_that_does_not_open_is_rechecked_and_reported_once():
    w = make()
    s = w.step(0.0, False, False, None, 'Permission denied')
    assert s.action is Action.NONE
    assert s.events[0].error and 'Permission denied' in s.events[0].text
    assert w.step(2.9, False, False, None).events == []
    assert w.step(3.0, False, False, None).events == []   # still reported
    s = w.step(6.0, True, False, None)
    assert s.action is Action.START
    assert [e.text for e in s.events] == ['device opens again']


def test_empty_backoff_rejected():
    with pytest.raises(ValueError):
        DriverWatch(1.0, 1.0, 1.0, [], 1.0)
