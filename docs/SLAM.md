# Scheduling experiments · 2026-12-13

## Reproduce the comparison

This historical benchmark embeds pinned revisions that require Python 3.12.
Keep its environment separate from the current Python 3.14 runtime.
Use the original slam-lab checkout with its benchmark dependencies
and robotics-bench at 0273be3. The controller needs no GitHub credentials
on the GPU host. From this repository root, examples/paired_worker.py emits
a script for slam_lab.remote.execute. It embeds only the pinned runtime
source archive, including private code. Use a trusted, disposable Linux
L4 host with an empty attempt directory and allow time for installation.
The generated script installs OpenCV development packages, Python packages
and NVIDIA TensorRT, then fetches TUM and DA3. Review upstream research terms.
Use a fresh output directory and verify artifacts before releasing the host.

```sh
mkdir -p reports
../slam-lab/.venv/bin/python examples/paired_worker.py > reports/paired-worker.sh
PYTHONPATH=../robotics-bench/src ../slam-lab/.venv/bin/python \
  examples/compare_slam.py /path/to/bundle/artifacts /path/to/rgbd_dataset_freiburg1_xyz
```

The protocol pins slam-lab 7e526a5 and robotics-runtime ae25885. A fresh
process loads two models and rebuilds and verifies the TensorRT blocks
before each replay. Seed zero. Same L4, input digests, TUM freiburg1_xyz,
stride one, 798 RGB images, DA3-Small at resolution 168, C++ tracking,
overlapping keys, maximum interval 16 and batched graph. The scheduler
only releases work. It cannot preempt an in-flight decode, tracker call
or learned recovery. The extra deadline observations use a common host
epoch from before dispatcher setup. Callback entry lag includes queued
work. Service includes decode and push. A miss means the online pose was
unavailable before the next sampled timestamp. The last pose has no next release.
Wall time includes release waits and backend drain. Do not compare paced
throughput with maximum unpaced capacity.

## Asynchronous flow and Rust ingress

Run the same comparison command above on a complete four-trial bundle.
Append one option to select the matching experiment. The script emits
one label and a JSON object per run. Use results only on successful exit.

| Option | Original baseline | Treatment | Repeat | Final baseline |
|---|---|---|---|---|
| Default scheduler comparison | replay (Python) | native1 | native2 | python2 |
| `--async-flow` | replay | async1 | async2 | baseline2 |
| `--rust-rgb` | replay | rust1 | rust2 | baseline2 |

The last two experiments require native scheduling throughout. Only the
middle pair uses asynchronous flow. In the Rust experiment the middle
pair also uses a bounded FIFO between the RGB decoder and tracking.
This comparison measures both changes together. Isolating ingress cost
would require an additional asynchronous baseline under matched conditions.

The verifier requires all 798 sampled timestamps in release order in
both trajectories. It checks native dispatch indices and drop flags.
For Rust it checks the closed and drained mailbox in `ingress.json`
against the frame count and rejects gaps, overwrites and expiration.
`ingress_full` counts backpressure retries. A retry can delay delivery
even with zero drops. Rust decodes before the consumer enters its callback,
so `dispatch_*` now includes decode and queue delay. Compare `ready_*`
across arms to include the entire delay from scheduled release.

- `missed` and `longest` use the 797 actual next releases.
- `fixed_missed` counts every online pose ready at or after its scheduled
  release plus 1/30 s, including the last. `fixed_deadlines`, `fixed_longest`
  and `fixed_p99_ms` give the denominator, worst consecutive misses and
  interpolated 99th percentile of all release-to-pose latencies.
- `first_ready_ms` and `first_fixed_missed` describe the initial frame.
  `fixed_after_1s_*` starts a fresh count and streak on the first release
  at least one second after the start. Both views use the original camera
  timestamps. Neither changes the rate of the input stream.
- `learned_waits.csv` splits initialization, pending-key waits on lost
  tracking, recovery and final drain. Each reason has a count, total and
  maximum in milliseconds. The verifier checks the combined lost and
  recovery time against the logged sum. Drain is outside online latency.
  `deferred_key_frames` and `rejected_flow_anchors` describe estimator
  decisions separately from frame drops.

As a regression check, rescoring the original L4 scheduler artifacts in
recorded order gave 314, 304, 300 and 314 fixed misses out of 798 per
trial. The next-release counts agree with the historical table below.

## Mac simulation

The first cold EDF layout spent 2.336 s in the first scan callback
and missed 259/260 deadlines. The first unprimed fixed-priority layout
missed one. The simulator loads lazily and the order confounds process
startup with OS caching. After a separate disposable scan, EDF, fixed,
fixed, EDF each ran original and moved-obstacle layouts. All eight traces
had 60 scans at 30 Hz and 200 decision ticks at 100 Hz. No misses or
budget overruns across 2080 jobs. First-layout warm-up was 21.8–24.8 ms.
Rerun verified eight files. These short synthetic trials measure scheduling
under scripted motion. They cannot establish worst-case timing or stability.

## Colab L4 · full route

All runs yielded 798 poses and 796 ground-truth associations. The native
arm used one ordered camera stream without any drops. All four raw
trajectories were rescored on the Mac. Sim(3) ATE is in metres. Latencies
are milliseconds from scheduled release to availability. The two arms
shared the same hardware, tracker digest, checkpoint, config, input and
reference. Native includes schedule construction and conversion overhead.

| Order | Misses / 797 | Already late at entry | Longest streak | p50 | p95 | p99 | Paced FPS | Online ATE | Corrected ATE |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Python 1 | 309 | 243 | 35 | 20.12 | 247.89 | 369.34 | 29.10 | 0.13482 | 0.12097 |
| C++ 1 | 306 | 233 | 34 | 20.79 | 265.67 | 347.38 | 29.07 | 0.13487 | 0.12131 |
| C++ 2 | 296 | 215 | 33 | 20.86 | 256.20 | 348.77 | 29.12 | 0.13126 | 0.11199 |
| Python 2 | 309 | 242 | 56 | 19.86 | 249.11 | 397.07 | 29.09 | 0.13390 | 0.12017 |

| Order | Entry lag p95 ms | Service p95 ms | Online RPE m | Corrected RPE m | Corrected SE(3) ATE m | GPU J/frame |
|---|---:|---:|---:|---:|---:|---:|
| Python 1 | 216.13 | 70.43 | 0.02938 | 0.03643 | 0.12489 | 1.126 |
| C++ 1 | 233.77 | 70.12 | 0.02942 | 0.03636 | 0.12507 | 1.149 |
| C++ 2 | 220.67 | 71.26 | 0.03004 | 0.03922 | 0.11958 | 1.180 |
| Python 2 | 213.86 | 70.73 | 0.02893 | 0.03540 | 0.12399 | 1.210 |

Translation RPE uses adjacent matched poses after Sim(3) alignment. Energy
estimates include the entire device during replay. Misses pooled by arm
were 618/1594 for Python and 602/1594 for C++. Both native trials had
worse p95 and lower p99. Two trials per arm on one route cannot establish
a reliable speedup or accuracy change. C++ 2 selected 62 keys with 32
sparse failures. The others selected 63 with 34. Asynchronous correction
timing can affect the estimator.

Of the 602 native misses, 448 were late before entering decode. Of 77
native late streaks, 45 began on a key. Median native callback service
was 68.9–70.0 ms on keys and 15.6–15.7 ms otherwise. A single ordered
release lane cannot prioritize work ahead of its own blocked callback.
Next measure learned recovery waits and decouple those from tracking with
a bounded correction queue. Retest with the same accuracy and coverage
checks. Do not promote the native scheduler to default on this evidence.

## Handoff

The Mac holds the protocol, session metadata, profiles, solver environment,
trajectories and rescore output under slam-lab/reports/l4-runtime1.
The L4 was released and usage returned to zero. Compare with the helper
above using the raw TUM folder because groundtruth_sha256 identifies the
original file and reference.tum is a normalized export. CI checks the
dispatcher separately. Remote integration used slam-lab PR 57, runtime
PR 1, robotics-bench PR 2 and the scheduled corridor uses robotics-lab PR 2.

To use the extension locally without changing the public lockfile, run
from the slam-lab checkout with its existing benchmark environment

```sh
uv run --no-sync --with ../robotics-runtime python -m pytest -q tests/test_benchmarks.py -k paced
```

For a configured model environment, use the same uv overlay with
scripts/benchmark_tum.py and append --paced --native-schedule.
The four recorded trials have offline W&B receipts and local Plotly
reports. Use reports/l4-runtime1/mlflow for this set. The older default
MLflow database still references the pre-move artifact directory.
