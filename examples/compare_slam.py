"""Read four sibling TUM runs. Run with robotics-bench and slam-lab installed."""

import argparse
import csv
import json
from collections.abc import Mapping
from math import isclose, isfinite
from pathlib import Path
from statistics import quantiles
from tempfile import TemporaryDirectory
from typing import NamedTuple


class Arm(NamedTuple):
    label: str
    scheduler: str = "native"
    async_flow: bool = False
    rust_rgb: bool = False

    def check(self, stats: Mapping[str, object]) -> None:
        if (
            stats["release_scheduler"] != self.scheduler
            or stats.get("async_flow", False) is not self.async_flow
            or stats.get("rust_rgb", False) is not self.rust_rgb
        ):
            raise ValueError(f"Unexpected scheduler, flow or ingress in {self.label}")


SCHEDULER = (Arm("replay", "python"), Arm("native1"), Arm("native2"), Arm("python2", "python"))
ASYNC = (
    Arm("replay"),
    Arm("async1", async_flow=True),
    Arm("async2", async_flow=True),
    Arm("baseline2"),
)
RUST = (
    Arm("replay"),
    Arm("rust1", async_flow=True, rust_rgb=True),
    Arm("rust2", async_flow=True, rust_rgb=True),
    Arm("baseline2"),
)


def fixed_budget(rows: list[dict[str, str]]) -> dict[str, float]:
    """Apply a separate 30 Hz deadline to every release, including the final pose."""
    releases = [float(row["release_s"]) for row in rows]
    ready = [float(row["online_ready_s"]) for row in rows]
    score = {}
    for prefix, threshold in (("fixed", 0), ("fixed_after_1s", 1)):
        streak = longest = misses = 0
        latency = []
        for release, finish in zip(releases, ready, strict=True):
            if release < releases[0] + threshold:
                continue
            latency.append(1000 * (finish - release))
            late = finish >= release + 1 / 30
            streak = streak + 1 if late else 0
            longest = max(longest, streak)
            misses += late
        score[f"{prefix}_deadlines"] = len(latency)
        score[f"{prefix}_missed"] = misses
        score[f"{prefix}_longest"] = longest
        if latency:
            score[f"{prefix}_p99_ms"] = (
                quantiles(latency, n=100, method="inclusive")[-1]
                if len(latency) > 1
                else latency[0]
            )
    score["first_ready_ms"] = 1000 * (ready[0] - releases[0])
    score["first_fixed_missed"] = int(ready[0] >= releases[0] + 1 / 30)
    return score


def learned_waits(path: Path, frames: int) -> dict[str, float]:
    waits: dict[str, list[float]] = {"init": [], "lost_wait": [], "recovery": [], "drain": []}
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            frame, reason, ms = int(row["frame"]), row["reason"], float(row["wait_ms"])
            if (
                reason not in waits
                or not isfinite(ms)
                or ms < 0
                or not 0 <= frame <= frames
                or (frame == 0) != (reason == "init")
                or (frame == frames) != (reason == "drain")
            ):
                raise ValueError("Invalid learned wait")
            waits[reason].append(ms)
    if len(waits["init"]) != 1 or len(waits["drain"]) > 1:
        raise ValueError("Invalid initialization or drain waits")
    score = {}
    for reason, times in waits.items():
        score[f"wait_{reason}_count"] = len(times)
        score[f"wait_{reason}_ms"] = sum(times)
        score[f"wait_{reason}_max_ms"] = max(times, default=0)
    return score


def check_dispatch(path: Path, frames: int) -> None:
    with path.open(newline="") as f:
        events = list(csv.DictReader(f))
    delivered = [int(r["index"]) for r in events if r["dropped"] == "False"]
    if delivered != list(range(frames)) or len(events) != frames:
        raise ValueError("Missing, dropped or reordered frame")


def check_ingress(stats: dict[str, int], frames: int) -> None:
    if (
        stats["accepted"] != frames
        or stats["delivered"] != frames
        or not stats["closed"]
        or any(stats[k] for k in ("expired", "overwritten", "gaps", "queued"))
    ):
        raise ValueError("Incomplete Rust RGB stream")


def main(root: Path, source: Path, arms: tuple[Arm, ...] = SCHEDULER) -> None:
    from robotics_bench.timing import read_slam
    from slam_lab.benchmark import sha256_file, tum_rgb_samples
    from slam_lab.evaluation import evaluate, read_tum, write_tum

    with TemporaryDirectory() as tmp:
        normalized = Path(tmp) / "reference.tum"
        write_tum(normalized, *read_tum(source / "groundtruth.txt"))
        reference_digest = sha256_file(normalized)
    samples, total = tum_rgb_samples(source, stride=1)
    stamps = [t for t, _ in samples]
    signature = None
    for arm in arms:
        label = arm.label
        trial = root / label
        folder = trial / "rgbd_dataset_freiburg1_xyz"
        env = json.loads((trial / "environment.json").read_text())
        result = json.loads((folder / "results.json").read_text())
        stats = result["statistics"]
        arm.check(stats)
        n = result["sampled_frames"]
        score = read_slam(folder / "release.csv")
        if (
            n != 798
            or n != total
            or result["sampling_stride"] != 1
            or stats["frames"] != n
            or score["deadlines"] != n - 1
            or stats["missed_deadlines"] != score["missed"]
            or not isclose(stats["online_latency_ms_p95"], score["ready_p95_ms"])
            or not isclose(stats["online_latency_ms_p99"], score["ready_p99_ms"])
        ):
            raise ValueError(f"Invalid counts or timing in {label}")
        if (
            sha256_file(folder / "inputs.json") != result["input_manifest_sha256"]
            or sha256_file(source / "groundtruth.txt") != result["groundtruth_sha256"]
            or sha256_file(source / "rgb.txt") != result["rgb_list_sha256"]
            or sha256_file(folder / "reference.tum") != reference_digest
        ):
            raise ValueError("Input or reference digest mismatch")
        spec = (
            [
                env[k]
                for k in (
                    "packages",
                    "device",
                    "seed",
                    "checkpoint_revision",
                    "checkpoint_hashes",
                    "resolution",
                    "sources",
                    "tracker_sha256",
                    "gpu",
                )
            ],
            [env["tensorrt"][k] for k in ("version", "precision", "blocks")],
            [
                result[k]
                for k in (
                    "sampling_stride",
                    "config",
                    "input_manifest_sha256",
                    "groundtruth_sha256",
                )
            ],
            [
                stats[k]
                for k in (
                    "execution_mode",
                    "max_pending_windows",
                    "keyframe_interval",
                    "overlap_keys",
                )
            ],
        )
        if signature is not None and spec != signature:
            raise ValueError("Unmatched trials")
        signature = spec
        with (folder / "release.csv").open() as f:
            rows = list(csv.DictReader(f))
        inputs = json.loads((folder / "inputs.json").read_text())
        if [item[0] for item in inputs] != stamps or [float(row["release_s"]) for row in rows] != [
            t - stamps[0] for t in stamps
        ]:
            raise ValueError("Release trace disagrees with input timestamps")
        score.update(fixed_budget(rows))
        if arm.async_flow:
            waits = learned_waits(folder / "learned_waits.csv", n)
            recovery = waits["wait_lost_wait_ms"] + waits["wait_recovery_ms"]
            if not isclose(recovery, stats["recovery_wait_ms"]):
                raise ValueError("Incorrect recovery wait total")
            score.update(waits)
        if arm.rust_rgb:
            ingress = json.loads((folder / "ingress.json").read_text())
            check_ingress(ingress, n)
            score.update({f"ingress_{k}": v for k, v in ingress.items()})
        keys = set(json.loads((folder / "keyframes.json").read_text()))
        starts = expired = key_starts = 0
        previous = False
        for i, row in enumerate(rows[:-1]):
            deadline = float(rows[i + 1]["release_s"])
            late = float(row["online_ready_s"]) >= deadline
            expired += int(float(row["callback_start_s"]) >= deadline)
            if late and not previous:
                starts += 1
                key_starts += int(i in keys)
            previous = late
        score.update(
            late_before_callback=expired, late_streaks=starts, streaks_beginning_on_key=key_starts
        )
        if arm.scheduler == "native":
            check_dispatch(folder / "dispatch.csv", n)
        for name, file in [("online", "trajectory_online.tum"), ("corrected", "trajectory.tum")]:
            if read_tum(folder / file)[0].tolist() != stamps:
                raise ValueError(f"Incomplete or reordered {name} trajectory in {label}")
            measured = evaluate(folder / "reference.tum", folder / file)
            for metric in ("ate_rmse_m", "rpe_translation_rmse_m", "matched_poses"):
                if not isclose(measured[metric], result["metrics"][name][metric], abs_tol=1e-8):
                    raise ValueError(f"Mismatch in {label} {name} {metric}")
                score[name + "_" + metric] = measured[metric]
        score["frames"] = len(rows)
        score["dropped_frames"] = total - len(rows)
        score["frame_coverage"] = len(rows) / total
        for field in (
            "deferred_key_frames",
            "rejected_flow_anchors",
            "recovery_wait_ms",
            "device_energy_j_per_frame",
        ):
            if field in stats:
                score[field] = stats[field]
        for field in (
            "keyframes",
            "sparse_failures",
            "replay_elapsed_s",
            "end_to_end_fps",
        ):
            score[field] = stats[field]
        print(label, json.dumps({k: round(v, 6) for k, v in score.items()}, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifacts", type=Path)
    parser.add_argument("sequence", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--async-flow",
        dest="arms",
        action="store_const",
        const=ASYNC,
        help="Compare baseline with async1 and async2 under native scheduling",
    )
    mode.add_argument(
        "--rust-rgb",
        dest="arms",
        action="store_const",
        const=RUST,
        help="Compare baseline with asynchronous flow plus Rust RGB ingress",
    )
    args = parser.parse_args()
    main(args.artifacts, args.sequence, args.arms or SCHEDULER)
