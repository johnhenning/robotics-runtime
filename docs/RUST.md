# Language choices across the robotics stack

Design assessment, December 2026. No Rust performance measurements yet.
The proposed split keeps research pipelines accessible in Python, native
compute near its current libraries, and tests Rust first on data boundaries.

## Where to start

**First pilot: offline trace validation in robotics-bench.** Give a small
Rust CLI the same release.csv inputs as robotics_bench.timing. Require
identical missing-data handling, strict next-frame deadlines, final-frame
exclusion and percentile interpolation. Extend it to recording integrity
checks and bounded streaming ingest only after equivalence. Keep raw times
in integer nanoseconds when available. Use shared golden files for both
implementations. Compare cold and warm wall time, CPU and peak RSS, verify
truncated records are rejected, and fuzz malformed timestamps. Keep Python
if this only adds packaging cost.

**Second pilot: message transport in robotics-core.** Transfer ownership
of bounded buffers through typed channels. Carry unit, frame, clock,
sequence and validity information. Make overflow observable and keep
ordered IMU samples separate from replaceable display data. Test producer
stalls, consumers exiting mid-stream, full queues and clock changes. Use
the [Send and Sync model](https://doc.rust-lang.org/book/ch16-04-extensible-concurrency-sync-and-send.html)
within safe Rust. References crossing native boundaries still need explicit
lifetime, alignment, synchronization and shutdown rules.

| Repository | Rust candidate | Keep in place initially |
|---|---|---|
| robotics-core | Message validation, transport, serialization and buffer ownership | Existing Python contracts as conformance fixtures |
| robotics-runtime | Trace collector, configuration checks, supervision outside the timed lane | C++20 dispatcher and C++ callback ABI boundaries |
| robotics-bench | Replay readers, digest verification, metrics CLI, artifact transfer | Python analysis, MLflow and W&B integration |
| robotics-sim | Deterministic scenario runner, parallel reset coordination | Native physics engines and Python environment wrappers |
| robotics-viz | Bounded recorder process and high-rate telemetry ingest | Python exploratory plots and existing recordings |
| slam-lab | Sensor packet decoding, timestamp association and dataset caches | OpenCV tracker, graph solvers, DA3 and TensorRT |
| perception-lab | Frame routing, metadata and shape checks, points filtering | Python training and CUDA inference kernels |
| prediction-lab | Track-history buffers and forecast validation | Model experimentation and accelerator code |
| reasoning-lab | Typed task state, goal validation and cancellation | Language model clients and prompt iteration |
| motion-planning-lab | Discrete search, occupancy grids and spatial indices | Existing numerical optimizers when adopted |
| control-lab | Embedded IO and command validation after target review | Existing simulation controllers and qualified vendor libraries |
| robotics-lab | Process lifecycle, health checks, launch manifests and replay | Scenario authoring and experiment configuration |

## Integration boundaries

- Start with files or a standalone process. Use [PyO3](https://pyo3.rs/)
  for batched Python calls only when IPC costs matter. Prefer a narrow
  [CXX bridge](https://cxx.rs/) for shared C++ types. No exceptions or
  panics may unwind across a foreign boundary. Define buffer ownership
  and CUDA completion events before attempting zero-copy access.
- The [Rerun Rust SDK](https://docs.rs/rerun/latest/rerun/) is a candidate
  for an independent writer. Verify recording compatibility with the
  existing viewer before switching versions. For ROS interoperability,
  test [rclrs](https://github.com/ros2-rust/ros2_rust) against the target
  ROS distribution, message types and QoS before relying on it.
- [Embedded Rust](https://docs.rust-embedded.org/book/intro/no-std.html)
  can run without the standard library. Validate MCU toolchain, HAL,
  memory budget, panic handling and watchdog behavior on target.
  Memory safety gives no worst-case execution guarantee.
- Keep asynchronous networking, allocation and file IO off the control
  lane. Measure latency under contention and injected failures, including
  backlog, missed deadlines and tail latency. Switching languages alone
  does not remove GPU stalls or long non-preemptive callbacks.
