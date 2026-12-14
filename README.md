# robotics-runtime

C++20 scheduling for robotics research.

## Execution model

Each dispatch runs one finite, non-preemptive lane on its caller. Start
separate invocations on separate threads for independent lanes. Offsets
use steady-clock nanoseconds. Ready jobs run by earliest absolute deadline
or by descending priority with EDF ties, then release order. Each period
is anchored to the original epoch. No cumulative sleep drift. Precompute
jobs and reserve queue and event storage before the epoch. Memory is
linear in the configured job count. Use finite horizons.

```python
from robotics_runtime import Task, run

samples = []
events = run([Task(5_000_000, 200, samples.append, budget_ns=2_000_000)])
print(sum(event.missed for event in events))
```

A deadline is exclusive. A job starting at or beyond its deadline is
skipped only if drop_expired is set. By default it runs and the miss is
recorded. A zero budget disables overrun checks. Budgets measure elapsed
callback time including GIL acquisition. They cannot interrupt a callback.
Errors propagate and stop the lane. Native callers can request cooperative
cancellation via a stop token, checked between jobs and at most every
50 ms of requested sleep. Python releases the GIL while waiting.
The finite replay API uses the next release as deadline and a sentinel
for the final frame. Exclude the tail from next-release scores. The SLAM
comparison also scores a fixed 30 Hz latency budget on every frame.

Ordinary user-space timers, Python callbacks, blocking and GPU work have
no guaranteed completion bound. This is a soft real-time research executor.
There is no OS priority change, preemption, admission guarantee or actuator access.

## Build and test

Use Python 3.12, uv and a C++20 compiler. Run uv sync --locked and
uv run --no-sync pytest -q. For C++ applications, add this repository
with CMake add_subdirectory and link the robotics_runtime interface
target. Run cmake -S . -B build, cmake --build build and ctest --test-dir build.

## Integration

- [Scheduled MuJoCo corridor](https://github.com/johnhenning/robotics-lab/blob/main/examples/scheduled.py)
  runs scan and decision tasks on one lane. Simulation time and host time stay separate.
- [SLAM experiment](docs/SLAM.md) compares source-timestamp releases to
  Python replay with a fixed RGB sequence. Trace scoring uses robotics-bench.
- [Language assessment](docs/RUST.md) considers Rust boundaries across all twelve projects.

## Task telemetry

Pass a single lane's events to the offline summarizer after dispatch.

```python
from dataclasses import asdict
from robotics_runtime.telemetry import summarize

for task, report in summarize(events).items():
    print(task, asdict(report))
```

Each task reports linearly interpolated p50, p95, p99 and maximum times
in nanoseconds. Response spans release through completion, including dispatch
delay and callback duration. Drops count as misses and contribute no latency
samples. Deadline scoring excludes the reserved replay deadline of 2**63 - 1,
while timing still includes the last callback. Completion Hz measures intervals
between the first and last completed callbacks, excluding leading and trailing
drops. Check drops and misses alongside this rate. Empty distributions and
rates with no positive completion span are None.

## Local experiment batches

Use the optional in-process batch runner with trusted Python callables.
Allocate an integer slot budget for concurrent experiments. The default
capacity is 64 jobs per batch and the default concurrency is one slot.

```python
from robotics_runtime import Task, run
from robotics_runtime.batch import Context, Job, run_batch
from robotics_runtime.telemetry import summarize


def trial(ctx: Context):
    if ctx.stop_requested():
        return None
    trace = run([Task(33_333_333, 30, lambda i: None)])
    return summarize(trace)[0]


jobs = [Job(name, trial, deadline_ns=2_000_000_000) for name in ("A", "B")]
for result in run_batch(jobs, slots=2):
    print(result.job_id, result.status, result.value)
```

The runner validates the entire batch before launching any work. It admits
jobs in input order, waiting for enough free slots for the next job. Threads
may begin or finish in a different order. Outcomes follow input order. Slots
are caller-defined reservations, with no enforcement of CPU, RAM or GPU use.
Use threads for independent native lanes that release the GIL or for I/O.
Callers must keep mutable episode state separate.

Deadlines are exclusive monotonic nanosecond offsets from one batch epoch,
including queue time. Signal cancellation from another thread with
`job.cancel.set()`. An expired or cancelled job skips the callback when
dispatched and reports a null start. Active callbacks must poll
`ctx.stop_requested()` between bounded work units. A running native lane in
the example completes before returning its slot. The runner waits for all
callbacks to return and cannot interrupt blocked code.

Ordinary callback exceptions produce a failed outcome with the exception
type only. The missed flag remains available even on failure. Otherwise a
timeout takes precedence over cancellation. Only completed jobs return a
value. The runner provides no process isolation, persistence or shell API.

## Optional bounded spin

The default `spin_ns=0` retains the original steady-clock sleep. To trade
CPU time for lower dispatch latency, pass `spin_ns=250_000` to `run` or
`replay`, or set `Clock::spin_ns` before native dispatch. Positive values
up to 1,000,000 ns enable repeated sleeps for half the remaining interval,
then a busy wait only inside the final window. The GIL stays released
throughout the wait. Long delays retain 50 ms cancellation checkpoints,
each with its own wait window. Short periods near or below the selected
window can occupy a whole core. The OS can still deschedule the caller.

Run `uv run --no-sync python examples/compare_wait.py` twice, adding
`--reverse` on the second run. Each row below represents one 301-release
lane with empty Python callbacks, period and deadline 33,333,333 ns,
on one local arm64 Mac. CPU is process time divided by wall time for
the entire run, expressed as a percentage of one core. Dispatch delay
is measured from release to callback dispatch, before acquiring the GIL.

| Order | Spin window (µs) | p99 dispatch delay (µs) | p99 response (µs) | CPU (%) | Completion Hz | Misses |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 0 | 10032.745 | 10047.194 | 0.080 | 29.969966 | 0 |
| 2 | 250 | 12.383 | 29.097 | 0.599 | 29.999936 | 0 |
| 3 | 250 | 3.210 | 23.907 | 0.581 | 30.000004 | 0 |
| 4 | 0 | 10032.557 | 10055.138 | 0.058 | 29.969954 | 0 |

This measures timer behavior with empty callbacks. Repeat with the actual
simulation, host load and latency budget before adopting a window.
