"""Read four sibling TUM runs. Run with robotics-bench and slam-lab installed."""

import argparse
import csv
import json
from math import isclose
from pathlib import Path
from tempfile import TemporaryDirectory

from robotics_bench.timing import read_slam
from slam_lab.benchmark import sha256_file
from slam_lab.evaluation import evaluate, read_tum, write_tum


def main(root: Path, source: Path) -> None:
    with TemporaryDirectory() as tmp:
        normalized = Path(tmp) / "reference.tum"
        write_tum(normalized, *read_tum(source / "groundtruth.txt"))
        reference_digest = sha256_file(normalized)
    signature = None
    for label, arm in zip(
        ("replay", "native1", "native2", "python2"),
        ("python", "native", "native", "python"),
        strict=True,
    ):
        trial = root / label
        folder = trial / "rgbd_dataset_freiburg1_xyz"
        env = json.loads((trial / "environment.json").read_text())
        result = json.loads((folder / "results.json").read_text())
        stats = result["statistics"]
        n = result["sampled_frames"]
        score = read_slam(folder / "release.csv")
        if (
            n != 798
            or stats["frames"] != n
            or score["deadlines"] != n - 1
            or stats["release_scheduler"] != arm
            or stats["missed_deadlines"] != score["missed"]
            or not isclose(stats["online_latency_ms_p95"], score["ready_p95_ms"])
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
        if arm == "native":
            with (folder / "dispatch.csv").open() as f:
                events = list(csv.DictReader(f))
            if [int(r["index"]) for r in events if r["dropped"] == "False"] != list(
                range(n)
            ) or len(events) != n:
                raise ValueError("Missing, dropped or reordered frame")
        for name, file in [("online", "trajectory_online.tum"), ("corrected", "trajectory.tum")]:
            measured = evaluate(folder / "reference.tum", folder / file)
            for metric in ("ate_rmse_m", "rpe_translation_rmse_m", "matched_poses"):
                if not isclose(measured[metric], result["metrics"][name][metric], abs_tol=1e-8):
                    raise ValueError(f"Mismatch in {label} {name} {metric}")
                score[name + "_" + metric] = measured[metric]
        for field in (
            "keyframes",
            "sparse_failures",
            "replay_elapsed_s",
            "end_to_end_fps",
            "device_energy_j_per_frame",
        ):
            score[field] = stats[field]
        print(label, json.dumps({k: round(v, 6) for k, v in score.items()}, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifacts", type=Path)
    parser.add_argument("sequence", type=Path)
    args = parser.parse_args()
    main(args.artifacts, args.sequence)
