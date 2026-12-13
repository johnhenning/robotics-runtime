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
