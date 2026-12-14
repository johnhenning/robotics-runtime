from dataclasses import asdict

from robotics_runtime import Task, run
from robotics_runtime.telemetry import summarize


def main() -> None:
    events = run([Task(5_000_000, 200, lambda _: None)])
    for task, report in summarize(events).items():
        print(task, asdict(report))


if __name__ == "__main__":
    main()
