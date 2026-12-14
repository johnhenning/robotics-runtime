"""Bounded local batches of trusted, cooperatively cancellable experiments."""

from collections.abc import Callable, Sequence
from concurrent.futures import FIRST_COMPLETED, Future, ThreadPoolExecutor, wait
from dataclasses import dataclass, field
from threading import Event
from time import monotonic_ns
from typing import Literal

Status = Literal["completed", "cancelled", "timed_out", "failed"]


@dataclass(frozen=True, slots=True)
class Context:
    job_id: str
    slots: int
    _cancel: Event
    _deadline: int | None

    def stop_requested(self) -> bool:
        return self._cancel.is_set() or (
            self._deadline is not None and monotonic_ns() >= self._deadline
        )


@dataclass(frozen=True, slots=True)
class Job:
    job_id: str
    callback: Callable[[Context], object]
    slots: int = 1
    deadline_ns: int | None = None
    cancel: Event = field(default_factory=Event)


@dataclass(frozen=True, slots=True)
class Outcome:
    job_id: str
    status: Status
    start_ns: int | None
    finish_ns: int
    missed: bool
    value: object = None
    error_type: str | None = None


def _execute(job: Job, epoch: int) -> Outcome:
    deadline = epoch + job.deadline_ns if job.deadline_ns is not None else None
    context = Context(job.job_id, job.slots, job.cancel, deadline)
    start = monotonic_ns()
    if deadline is not None and start >= deadline:
        return Outcome(job.job_id, "timed_out", None, start - epoch, True)
    if job.cancel.is_set():
        return Outcome(job.job_id, "cancelled", None, start - epoch, False)

    error = None
    value = None
    try:
        value = job.callback(context)
    except Exception as exc:
        error = type(exc).__name__
    finish = monotonic_ns()
    missed = deadline is not None and finish >= deadline
    status: Status = "completed"
    if error is not None:
        status = "failed"
    elif missed:
        status = "timed_out"
    elif job.cancel.is_set():
        status = "cancelled"
    return Outcome(
        job.job_id,
        status,
        start - epoch,
        finish - epoch,
        missed,
        value if status == "completed" else None,
        error,
    )


def run_batch(jobs: Sequence[Job], *, slots: int = 1, capacity: int = 64) -> tuple[Outcome, ...]:
    """Admit FIFO within a slot budget. Deadlines are relative to the batch epoch."""
    if type(slots) is not int or slots < 1 or type(capacity) is not int or capacity < 1:
        raise ValueError("Require positive integer slots and capacity")
    if not 1 <= len(jobs) <= capacity:
        raise ValueError("Batch empty or over capacity")
    batch = tuple(jobs)
    ids = set()
    for job in batch:
        if not isinstance(job.job_id, str) or not job.job_id.strip() or job.job_id in ids:
            raise ValueError("Require unique nonempty job IDs")
        ids.add(job.job_id)
        if type(job.slots) is not int or not 1 <= job.slots <= slots:
            raise ValueError("Job exceeds slot budget or has invalid demand")
        if job.deadline_ns is not None and (
            type(job.deadline_ns) is not int or job.deadline_ns < 1
        ):
            raise ValueError("Require positive deadline offset")
        if not callable(job.callback) or not isinstance(job.cancel, Event):
            raise ValueError("Require a callable and cancellation event")

    active: dict[Future[Outcome], int] = {}
    outcomes: dict[str, Outcome] = {}
    cursor = 0
    available = slots
    with ThreadPoolExecutor(max_workers=min(slots, len(batch))) as pool:
        epoch = monotonic_ns()
        while cursor < len(batch) or active:
            while cursor < len(batch) and batch[cursor].slots <= available:
                job = batch[cursor]
                available -= job.slots
                active[pool.submit(_execute, job, epoch)] = job.slots
                cursor += 1
            done, _ = wait(active, return_when=FIRST_COMPLETED)
            for future in done:
                available += active.pop(future)
                outcome = future.result()
                outcomes[outcome.job_id] = outcome
    return tuple(outcomes[job.job_id] for job in batch)
