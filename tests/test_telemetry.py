import time

import pytest

from robotics_runtime import Event, Task, replay, run
from robotics_runtime.telemetry import Distribution, summarize


def test_mixed_lane() -> None:
    rows = [
        Event(0, 0, 0, 100, 5, 10, False, False, False),
        Event(1, 0, 0, 10, 10, 10, True, True, False),
        Event(0, 1, 100, 200, 100, 200, False, True, True),
        Event(0, 2, 150, 175, 200, 200, True, True, False),
    ]
    report = summarize(iter(rows))
    a, b = report[0], report[1]
    assert (a.jobs, a.dropped, a.scored, a.misses, a.overruns) == (3, 1, 3, 2, 1)
    assert a.completion_hz == 1e9 / 190
    assert a.response_ns == Distribution(55, 95.5, 99.1, 100)
    assert a.callback_ns == Distribution(52.5, 95.25, 99.05, 100)
    assert a.dispatch_delay_ns == Distribution(2.5, 4.75, 4.95, 5)
    assert b.jobs == b.dropped == b.scored == b.misses == 1
    assert b.response_ns is b.callback_ns is b.dispatch_delay_ns is b.completion_hz is None


def test_native_drop_and_replay_tail() -> None:
    events = run(
        [
            Task(1_000_000, 1, lambda _: time.sleep(0.003), priority=1),
            Task(1_000_000, 1, lambda _: pytest.fail("Expired callback"), drop_expired=True),
        ],
        policy="fixed",
    )
    report = summarize(events)
    assert report[1].dropped == report[1].misses == 1
    assert report[0].response_ns == Distribution(*([events[0].finish_ns] * 4))
    tail = summarize(replay([0], lambda _: None))[0]
    assert tail.jobs == 1 and tail.scored == tail.misses == 0
    assert tail.response_ns is not None and tail.completion_hz is None


def test_invalid_and_empty_trace() -> None:
    assert summarize([]) == {}
    with pytest.raises(ValueError, match="finish"):
        summarize([Event(0, 0, 1, 3, 2, 1, False, False, False)])
    with pytest.raises(ValueError, match="deadline"):
        summarize([Event(0, 0, 1, 1, 2, 3, False, True, False)])
