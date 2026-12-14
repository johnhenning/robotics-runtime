from threading import Barrier, Event, Lock

import pytest

from robotics_runtime import batch
from robotics_runtime.batch import Context, Job, run_batch


def test_concurrency_reservations_and_failure_isolation() -> None:
    lock = Lock()
    barrier = Barrier(2, timeout=5)
    used = 0
    peak = 0

    def measure(ctx: Context) -> str:
        nonlocal used, peak
        with lock:
            used += ctx.slots
            peak = max(used, peak)
        try:
            if ctx.job_id != "exclusive":
                barrier.wait()
            if ctx.job_id == "failure":
                raise LookupError("private details")
            return ctx.job_id
        finally:
            with lock:
                used -= ctx.slots

    jobs = [Job("heavy", measure, 2), Job("failure", measure), Job("exclusive", measure, 3)]
    a, b, c = run_batch(jobs, slots=3)
    assert peak == 3 and used == 0
    assert (a.value, b.value, c.value) == ("heavy", None, "exclusive")
    assert b.status == "failed" and b.error_type == "LookupError"
    assert c.start_ns is not None and c.start_ns >= max(a.finish_ns, b.finish_ns)


def test_cancel_running_and_queued() -> None:
    stop = Event()

    def work(ctx: Context) -> int:
        assert not ctx.stop_requested()
        stop.set()
        assert ctx.stop_requested()
        return 42

    a, b, c = run_batch(
        [
            Job("running", work, cancel=stop),
            Job("queued", lambda _: pytest.fail("cancelled"), cancel=stop),
            Job("next", lambda _: 7),
        ]
    )
    assert a.status == b.status == "cancelled"
    assert a.value is None and a.start_ns is not None and b.start_ns is None
    assert c.status == "completed" and c.value == 7


def test_deadlines_include_queue_and_match_boundary(monkeypatch: pytest.MonkeyPatch) -> None:
    now = 100
    monkeypatch.setattr(batch, "monotonic_ns", lambda: now)

    def work(ctx: Context) -> str:
        nonlocal now
        assert not ctx.stop_requested()
        now += 10
        assert ctx.stop_requested()
        return "late"

    def fail(_: Context) -> None:
        nonlocal now
        now += 4
        raise RuntimeError

    a, b, c = run_batch(
        [
            Job("slow", work, deadline_ns=10),
            Job("queued", lambda _: pytest.fail("expired"), deadline_ns=9),
            Job("failed", fail, deadline_ns=13),
        ]
    )
    assert a.missed and a.start_ns == 0 and a.finish_ns == 10 and a.value is None
    assert b.missed and b.start_ns is None and b.finish_ns == 10
    assert a.status == b.status == "timed_out"
    assert c.missed and c.status == "failed" and c.finish_ns == 14


def test_invalid_batch_never_starts() -> None:
    def reject(_: Context) -> None:
        pytest.fail("Validation must precede callbacks")

    first = Job("trial", reject)
    for invalid in (first, Job("", reject), Job("b", reject, 2), Job("c", reject, deadline_ns=0)):
        with pytest.raises(ValueError):
            run_batch([first, invalid])
    with pytest.raises(ValueError):
        run_batch([first, Job("b", reject)], capacity=1)
    with pytest.raises(ValueError):
        run_batch([])
    with pytest.raises(ValueError):
        run_batch([first], slots=0)
