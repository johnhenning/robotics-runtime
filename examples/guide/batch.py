from robotics_runtime import Task, run
from robotics_runtime.batch import Context, Job, run_batch
from robotics_runtime.telemetry import TaskReport, summarize


def main() -> None:
    def trial(ctx: Context) -> TaskReport | None:
        if ctx.stop_requested():
            return None
        trace = run([Task(33_333_333, 30, lambda i: None)])
        return summarize(trace)[0]

    jobs = [Job(name, trial, deadline_ns=2_000_000_000) for name in ("A", "B")]
    for result in run_batch(jobs, slots=2):
        print(result.job_id, result.status, result.value)


if __name__ == "__main__":
    main()
