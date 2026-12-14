import json

import pytest

from robotics_runtime.methods import methods


def test_native_comparison() -> None:
    results = {m.name: m.run(41, {"load_percent": 150}) for m in methods()}
    assert set(results) == {"edf", "fixed", "drop-expired"}
    assert len({x["metrics"]["offered_ms"] for x in results.values()}) == 1
    for method in methods():
        result = results[method.name]
        json.dumps(result, allow_nan=False)
        assert method.run(41, {"load_percent": 150}) == result
        metrics = result["metrics"]
        assert metrics["jobs"] == 320
        assert metrics["drops"] <= metrics["misses"] <= metrics["jobs"]
        assert metrics["misses"] == sum(task["misses"] for task in result["tasks"].values())
        if method.name == "drop-expired":
            assert metrics["drops"] > 0
            assert metrics["busy_ms"] < metrics["offered_ms"]
        else:
            assert metrics["drops"] == 0
            assert metrics["busy_ms"] == metrics["offered_ms"]
    assert (
        results["fixed"]["metrics"]["control_misses"] < results["edf"]["metrics"]["control_misses"]
    )


def test_light_load_and_invalid_options() -> None:
    for method in methods():
        result = method.run(1, {"cycles": 1, "load_percent": 1})
        assert result["metrics"]["misses"] == 0
        assert result["metrics"]["jobs"] == 8
        for options in ({"cycles": False}, {"load_percent": 0}, {"host": "remote"}):
            with pytest.raises(ValueError):
                method.run(1, options)
