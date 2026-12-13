import pytest

from robotics_runtime import Task, replay, run


def test_callbacks() -> None:
    seen = []
    events = run([Task(1000000, 3, seen.append)])
    assert seen == [0, 1, 2]
    assert [e.release_ns for e in events] == [0, 1000000, 2000000]
    assert all(e.finish_ns >= e.start_ns >= e.release_ns for e in events)


def test_replay() -> None:
    seen = []
    events = replay([0, 1, 3, 100000], seen.append)
    assert seen == [0, 1, 2, 3] and len(events) == 4
    assert [e.deadline_ns for e in events[:-1]] == [1, 3, 100000]
    with pytest.raises(ValueError):
        replay([0, 1, 1], seen.append)
    with pytest.raises(ValueError):
        run([Task(10, 1, seen.append, budget_ns=11)])


def test_priority_and_errors() -> None:
    seen = []
    a = Task(10000, 1, lambda i: seen.append(0))
    b = Task(20000, 1, lambda i: seen.append(1), priority=1)
    run([a, b])
    run([a, b], policy="fixed")
    assert seen == [0, 1, 1, 0]

    def fail(_: int) -> None:
        raise RuntimeError("worker")

    with pytest.raises(RuntimeError, match="worker"):
        replay([0, 100], fail)
