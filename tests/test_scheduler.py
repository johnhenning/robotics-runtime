import pytest

from robotics_runtime import Event, Task, replay, run, scheduler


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


def test_single_release_keeps_input_and_unbounded_tail() -> None:
    offsets = [0]
    seen = []
    (event,) = replay(offsets, seen.append)
    assert offsets == seen == [0]
    assert event.deadline_ns == 2**63 - 1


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


@pytest.mark.parametrize("spin_ns", [0, 1, 250_000, 1_000_000])
def test_wait_window_preserves_releases_and_order(spin_ns: int) -> None:
    seen = []
    events = run([Task(2_000_000, 3, seen.append)], spin_ns=spin_ns)
    assert seen == [0, 1, 2]
    offsets = [0, 2_000_000, 4_000_000]
    assert [e.release_ns for e in events] == offsets
    assert all(e.start_ns >= e.release_ns for e in events)
    replayed = replay(offsets, seen.append, spin_ns=spin_ns)
    assert seen == [0, 1, 2] * 2
    assert all(e.start_ns >= e.release_ns for e in replayed)
    assert replayed[-1].deadline_ns == 2**63 - 1


@pytest.mark.parametrize("spin_ns", [-1, 1_000_001, True, 2**80])
def test_invalid_spin_window(spin_ns: int) -> None:
    seen = []
    with pytest.raises(ValueError, match="spin_ns"):
        run([Task(1, 1, seen.append)], spin_ns=spin_ns)
    with pytest.raises(ValueError, match="spin_ns"):
        replay([0], seen.append, spin_ns=spin_ns)
    assert not seen


def test_public_scheduler_exports() -> None:
    assert Task is scheduler.Task and Event is scheduler.Event
    assert run is scheduler.run and replay is scheduler.replay
    (event,) = scheduler.replay([0], lambda _: None)
    assert isinstance(event, Event)
