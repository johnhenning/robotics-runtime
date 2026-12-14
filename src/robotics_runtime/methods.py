"""Compare the native dispatcher on one synthetic, non-preemptive lane."""

from functools import partial
from importlib import import_module
from random import Random
from typing import Any

from robolab_methods import Method, serve

from .scheduler import Event
from .telemetry import summarize

# Name, period, relative deadline and execution budget, all in milliseconds.
_TASKS = (("control", 10, 8, 3), ("vision", 25, 20, 10), ("mapping", 50, 50, 14))


def _run(seed: int, config: dict[str, Any], *, policy: str) -> dict[str, Any]:
    if config.keys() - {"cycles", "load_percent"}:
        raise ValueError("Expected only cycles and load_percent")
    cycles = config.get("cycles", 40)
    load = config.get("load_percent", 100)
    if type(cycles) is not int or not 1 <= cycles <= 1000:
        raise ValueError("cycles must be an integer in [1, 1000]")
    if type(load) is not int or not 1 <= load <= 300:
        raise ValueError("load_percent must be an integer in [1, 300]")

    rng = Random(seed)
    rows = []
    durations: list[list[int]] = []
    for task, (_, period, deadline, budget) in enumerate(_TASKS):
        costs = []
        for i in range(50 * cycles // period):
            release = i * period * 1_000_000
            rows.append(
                (
                    task,
                    i,
                    release,
                    release + deadline * 1_000_000,
                    budget * 1_000_000,
                    -task,
                    policy == "drop-expired",
                )
            )
            # Draw costs by task and release index, independent of dispatch order and drops.
            costs.append(budget * load * rng.randint(60, 150) * 100)
        durations.append(costs)

    simulate = import_module("robotics_runtime._native").simulate
    events = [Event(*row) for row in simulate(rows, policy == "fixed", durations)]
    reports = summarize(events)
    misses = sum(e.missed for e in events)
    dropped = sum(e.dropped for e in events)
    latencies = sorted(e.finish_ns - e.release_ns for e in events if not e.dropped)
    return {
        "clock": "simulated",
        "metrics": {
            "jobs": len(events),
            "offered_ms": sum(map(sum, durations)) / 1e6,
            "misses": misses,
            "drops": dropped,
            "control_misses": reports[0].misses,
            "overruns": sum(e.overrun for e in events),
            "on_time_fraction": 1 - misses / len(events),
            "completed_p99_ms": latencies[(99 * len(latencies) - 1) // 100] / 1e6,
            "busy_ms": sum(e.finish_ns - e.start_ns for e in events) / 1e6,
        },
        "tasks": {
            _TASKS[i][0]: {"jobs": r.jobs, "misses": r.misses, "drops": r.dropped}
            for i, r in reports.items()
        },
    }


def methods() -> list[Method]:
    return [
        Method("edf", "Earliest absolute deadline first", partial(_run, policy="edf")),
        Method(
            "fixed", "Rate-monotonic priority, fastest task first", partial(_run, policy="fixed")
        ),
        Method(
            "drop-expired",
            "EDF skipping jobs already at their deadline",
            partial(_run, policy="drop-expired"),
        ),
    ]


def main() -> None:
    serve("robotics-runtime", methods())
