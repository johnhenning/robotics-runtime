from robotics_runtime import Task, run


def main() -> None:
    samples = []
    events = run([Task(5_000_000, 200, samples.append, budget_ns=2_000_000)])
    print(sum(event.missed for event in events))


if __name__ == "__main__":
    main()
