from pathlib import Path

import pytest
from compare_slam import (
    ASYNC,
    RUST,
    SCHEDULER,
    check_dispatch,
    check_ingress,
    fixed_budget,
    learned_waits,
)


def test_experiment_arms() -> None:
    assert [a.label for a in SCHEDULER] == ["replay", "native1", "native2", "python2"]
    assert [a.scheduler for a in SCHEDULER] == ["python", "native", "native", "python"]
    native = {"release_scheduler": "native"}
    flow = dict(native, async_flow=True)
    for arms, prefix in ((ASYNC, "async"), (RUST, "rust")):
        assert [a.label for a in arms] == ["replay", prefix + "1", prefix + "2", "baseline2"]
        for baseline in (arms[0], arms[3]):
            baseline.check(native)
            with pytest.raises(ValueError):
                baseline.check(flow)
        for arm in arms[1:3]:
            arm.check(dict(flow, rust_rgb=prefix == "rust"))
            with pytest.raises(ValueError):
                arm.check(native)
            with pytest.raises(ValueError):
                arm.check(dict(flow, rust_rgb=prefix != "rust"))
            with pytest.raises(ValueError):
                arm.check(dict(flow, release_scheduler="python", rust_rgb=prefix == "rust"))
    with pytest.raises(ValueError):
        RUST[1].check(dict(native, rust_rgb=True))


def test_fixed_budget_exclusive_includes_tail_and_resets_at_one_second() -> None:
    score = fixed_budget(
        [
            {"release_s": str(t), "online_ready_s": str(t + dt)}
            for t, dt in [(0, 1 / 30), (0.2, 0.01), (0.95, 0.04), (1, 0.05), (1.1, 0.08)]
        ]
    )
    assert score["first_ready_ms"] == pytest.approx(1000 / 30)
    assert score["first_fixed_missed"] == 1
    assert score["fixed_deadlines"] == 5
    assert score["fixed_missed"] == 4
    assert score["fixed_longest"] == 3
    assert score["fixed_p99_ms"] == pytest.approx(78.8)
    assert score["fixed_after_1s_deadlines"] == score["fixed_after_1s_missed"] == 2
    assert score["fixed_after_1s_longest"] == 2
    assert score["fixed_after_1s_p99_ms"] == pytest.approx(79.7)


def test_separate_recovery_and_drain(tmp_path: Path) -> None:
    waits = tmp_path / "learned_waits.csv"
    waits.write_text(
        "frame,reason,wait_ms\n0,init,10\n1,lost_wait,2\n1,recovery,5\n2,recovery,7\n3,drain,20\n"
    )
    score = learned_waits(waits, 3)
    assert score["wait_init_ms"] == 10
    assert score["wait_lost_wait_ms"] == 2
    assert score["wait_recovery_count"] == 2
    assert score["wait_recovery_ms"] == 12
    assert score["wait_recovery_max_ms"] == 7
    assert score["wait_drain_ms"] == 20


@pytest.mark.parametrize("row", ["0,init,nan", "0,init,-1", "2,drain,5", "1,unknown,2", "1,init,2"])
def test_bad_waits(tmp_path: Path, row: str) -> None:
    waits = tmp_path / "learned_waits.csv"
    waits.write_text(f"frame,reason,wait_ms\n0,init,10\n{row}\n")
    with pytest.raises(ValueError):
        learned_waits(waits, 3)


@pytest.mark.parametrize("row", ["0,False", "1,True", "2,False", ""])
def test_complete_native_dispatch(tmp_path: Path, row: str) -> None:
    events = tmp_path / "dispatch.csv"
    events.write_text(f"index,dropped\n0,False\n{row}\n")
    with pytest.raises(ValueError):
        check_dispatch(events, 2)


def test_full_retries_are_not_drops() -> None:
    stats = dict(
        accepted=5, delivered=5, closed=1, full=8, expired=0, overwritten=0, gaps=0, queued=0
    )
    check_ingress(stats, 5)
    for metric in ("accepted", "delivered", "closed", "expired", "overwritten", "gaps", "queued"):
        with pytest.raises(ValueError):
            check_ingress(stats | {metric: int(not stats[metric])}, 5)
