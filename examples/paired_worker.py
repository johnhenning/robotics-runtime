"""Emit a trusted remote.worker shell script to stdout from this repo root."""

import base64
import hashlib
import subprocess

from slam_lab.remote import worker

SLAM = "7e526a5cc19af90dff6ecfcc9acd8789297cda4c"
RUNTIME = "ae2588566923b809151959c34ea5e6a2ae1dfa36"


def protocol() -> str:
    archive = subprocess.check_output(
        [
            "git",
            "archive",
            "--format=tar.gz",
            RUNTIME,
            "pyproject.toml",
            "setup.py",
            "include",
            "src",
            "tests",
            "MANIFEST.in",
        ]
    )
    code = base64.b64encode(archive).decode()
    base = worker(
        SLAM,
        None,
        "freiburg1_xyz",
        stride=1,
        paced=True,
        batched_graph=True,
        hybrid_interval=16,
        overlap_keys=True,
        trt_mlp=True,
        install_opencv=True,
    )
    program = ".venv/bin/python -u scripts/benchmark_tum.py"
    setup, command = base.split(program)
    if command.count("--device cuda") != 1 or command.count("$out/replay") != 1:
        raise ValueError("Unexpected benchmark command")
    script = (
        setup
        + f"""
echo {RUNTIME} > "$out/runtime-commit"
echo {code} | base64 -d > ../runtime.tar.gz
echo '{hashlib.sha256(archive).hexdigest()}  ../runtime.tar.gz' | sha256sum -c -
mkdir ../runtime
tar xzf ../runtime.tar.gz -C ../runtime
uv pip install --no-deps ../runtime
uv pip freeze > "$out/freeze.txt"
.venv/bin/python -m pytest -q ../runtime/tests/test_scheduler.py tests/test_benchmarks.py -k 'paced or scheduler'
"""
    )
    for label in ("replay", "native1", "native2", "python2"):
        flag = "--native-schedule" if label.startswith("native") else ""
        script += (
            f"echo Starting {label}\n"
            + program
            + command.replace("$out/replay", "$out/" + label).replace(
                "--device cuda", flag + " --device cuda"
            )
        )
    return script


if __name__ == "__main__":
    print(protocol(), end="")
