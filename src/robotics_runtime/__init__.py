"""Finite, non-preemptive C++20 scheduling lanes. All offsets are nanoseconds."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from importlib import import_module
from typing import NamedTuple

_execute = import_module("robotics_runtime._native").execute


class Event(NamedTuple):
    task: int
    index: int
    release_ns: int
    deadline_ns: int
    start_ns: int
    finish_ns: int
    dropped: bool
    missed: bool
    overrun: bool


@dataclass(frozen=True)
class Task:
    period_ns: int
    count: int
    callback: Callable[[int], None]
    deadline_ns: int | None = None
    budget_ns: int = 0
    priority: int = 0
    drop_expired: bool = False
    phase_ns: int = 0


def _check_spin(spin_ns: int) -> None:
    if type(spin_ns) is not int or not 0 <= spin_ns <= 1_000_000:
        raise ValueError("spin_ns must be an integer between 0 and 1000000")


def run(tasks: Sequence[Task], *, policy: str = "edf", spin_ns: int = 0) -> list[Event]:
    """Run callbacks on the calling thread. Higher priorities run first under fixed."""
    _check_spin(spin_ns)
    if policy not in ("edf", "fixed") or not tasks:
        raise ValueError("Expected tasks and edf or fixed policy")
    tasks = tuple(tasks)
    rows = []
    for i, t in enumerate(tasks):
        if t.period_ns <= 0 or t.count <= 0 or t.phase_ns < 0 or not callable(t.callback):
            raise ValueError("Invalid periodic task")
        deadline = t.period_ns if t.deadline_ns is None else t.deadline_ns
        for k in range(t.count):
            release = t.phase_ns + k * t.period_ns
            rows.append(
                (i, k, release, release + deadline, t.budget_ns, t.priority, t.drop_expired)
            )

    def call(task: int, index: int) -> None:
        tasks[task].callback(index)

    return [Event(*e) for e in _execute(rows, policy == "fixed", call, spin_ns)]


def replay(
    offsets_ns: Sequence[int], push: Callable[[int], None], *, spin_ns: int = 0
) -> list[Event]:
    """Deliver every sample in order. Exclude the sentinel tail from deadline scoring."""
    _check_spin(spin_ns)
    offsets = list(offsets_ns)
    if not offsets or offsets[0] != 0 or any(a >= b for a, b in zip(offsets, offsets[1:])):
        raise ValueError("Need increasing offsets starting at zero")
    rows = [
        (0, i, r, d, 0, 0, False)
        for i, (r, d) in enumerate(zip(offsets, offsets[1:] + [2**63 - 1], strict=True))
    ]

    def call(task: int, index: int) -> None:
        push(index)

    return [Event(*e) for e in _execute(rows, False, call, spin_ns)]
