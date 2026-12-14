"""Post-dispatch measurements for one finite lane. Never runs inside a callback."""

from collections import defaultdict
from collections.abc import Iterable
from dataclasses import dataclass

from robotics_runtime import Event


@dataclass(frozen=True)
class Distribution:
    p50: float
    p95: float
    p99: float
    maximum: int


@dataclass(frozen=True)
class TaskReport:
    jobs: int
    dropped: int
    scored: int
    misses: int
    overruns: int
    completion_hz: float | None
    response_ns: Distribution | None
    dispatch_delay_ns: Distribution | None
    callback_ns: Distribution | None


def _distribution(values: Iterable[int]) -> Distribution | None:
    samples = sorted(values)
    if not samples:
        return None

    def percentile(p: int) -> float:
        index, rem = divmod((len(samples) - 1) * p, 100)
        base = samples[index]
        return float(base) if not rem else base + (samples[index + 1] - base) * rem / 100

    return Distribution(percentile(50), percentile(95), percentile(99), samples[-1])


def summarize(events: Iterable[Event]) -> dict[int, TaskReport]:
    """Group one dispatch by task. The replay sentinel affects deadline scoring only."""
    groups: dict[int, list[Event]] = defaultdict(list)
    for event in events:
        if not 0 <= event.release_ns <= event.start_ns <= event.finish_ns:
            raise ValueError("Invalid release, start or finish time")
        if event.deadline_ns <= event.release_ns:
            raise ValueError("Invalid deadline")
        groups[event.task].append(event)

    reports = {}
    for task, jobs in groups.items():
        completed = [e for e in jobs if not e.dropped]
        scored = [e for e in jobs if e.deadline_ns != 2**63 - 1]
        finishes = [e.finish_ns for e in completed]
        span = max(finishes) - min(finishes) if finishes else 0
        reports[task] = TaskReport(
            jobs=len(jobs),
            dropped=len(jobs) - len(completed),
            scored=len(scored),
            misses=sum(e.missed for e in scored),
            overruns=sum(e.overrun for e in completed),
            completion_hz=(len(completed) - 1) * 1e9 / span if span else None,
            response_ns=_distribution(e.finish_ns - e.release_ns for e in completed),
            dispatch_delay_ns=_distribution(e.start_ns - e.release_ns for e in completed),
            callback_ns=_distribution(e.finish_ns - e.start_ns for e in completed),
        )
    return reports
