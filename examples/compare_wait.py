"""Compare empty 30 Hz lanes under default and bounded-spin waits. Emit JSON lines."""

import argparse
import json
from dataclasses import asdict
from time import perf_counter_ns, process_time_ns

from robotics_runtime import Task, run
from robotics_runtime.telemetry import summarize


def measure(count: int, spin_ns: int) -> dict[str, object]:
    task = Task(33_333_333, count, lambda _: None)
    begin = perf_counter_ns()
    cpu = process_time_ns()
    trace = run([task], spin_ns=spin_ns)
    cpu = process_time_ns() - cpu
    elapsed = perf_counter_ns() - begin
    return {
        "spin_ns": spin_ns,
        "period_ns": task.period_ns,
        "elapsed_ns": elapsed,
        "cpu_ns": cpu,
        "cpu_percent_one_core": 100 * cpu / elapsed,
        **asdict(summarize(trace)[0]),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=301)
    parser.add_argument("--spin-ns", type=int, default=250_000)
    parser.add_argument("--reverse", action="store_true")
    args = parser.parse_args()
    if args.count < 2 or not 1 <= args.spin_ns <= 1_000_000:
        parser.error("Need at least two releases and spin-ns in [1, 1000000]")
    for window in (args.spin_ns, 0) if args.reverse else (0, args.spin_ns):
        print(json.dumps(measure(args.count, window), allow_nan=False), flush=True)
