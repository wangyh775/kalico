import math

import pytest

from klippy.extras.continuous_e_plan import ContinuousEPlan


def test_continuous_profile_preserves_velocity_and_distance_bounds():
    plan = ContinuousEPlan(3.0, 100.0, 21.0, 0.5)
    segments = []
    for _ in range(1000):
        # Simulated progress only; not MCU feedback.
        progress = max(plan.executed, plan.planned - 0.12)
        segment = plan.advance(progress)
        if segment is not None:
            if segments:
                assert segment.start_velocity == pytest.approx(
                    segments[-1].end_velocity
                )
                assert segment.start_distance == pytest.approx(
                    segments[-1].end_distance
                )
            segments.append(segment)
        assert plan.pending + plan.brake_distance() <= 0.5 + 1e-9
        assert plan.planned + plan.brake_distance() <= 21.0 + 1e-9
        if plan.planning_done:
            break
    assert plan.planning_done
    assert segments[0].start_velocity == 0.0
    assert segments[-1].end_velocity == pytest.approx(0.0)
    assert any(
        s.start_velocity == 3.0 and s.acceleration == 0.0 for s in segments
    )
    assert all(s.end_velocity > 0.0 for s in segments[:-1])
    assert plan.planned == pytest.approx(21.0, abs=0.076)
    assert not plan.drained
    assert plan.advance(plan.planned) is None
    assert plan.drained


@pytest.mark.parametrize("stop_after", [0, 1, 2, 3, 7, 30])
def test_cancel_reserves_braking_even_without_progress(stop_after):
    plan = ContinuousEPlan(3.0, 100.0, 30.0, 0.5)
    for _ in range(stop_after):
        plan.advance(max(0.0, plan.planned - 0.2))
    before = plan.planned
    v = plan.velocity
    segment = plan.advance(plan.executed, stop=True)
    assert plan.planning_done
    if v:
        assert segment is not None
        assert segment.start_velocity == v
        assert segment.acceleration == -100.0
        assert plan.planned - before == pytest.approx(v * v / 200.0)
    else:
        assert segment is None
    assert plan.pending <= 0.5 + 1e-9
    assert plan.advance(plan.executed) is None
    assert plan.advance(plan.planned, stop=False) is None
    assert plan.drained


def test_backpressure_does_not_commit_more_motion():
    plan = ContinuousEPlan(3.0, 100.0, 30.0, 0.5)
    for _ in range(100):
        segment = plan.advance(0.0)
        if segment is None:
            break
    else:
        pytest.fail("pending limit was not enforced")
    before = plan.planned
    assert plan.advance(0.0) is None
    assert plan.planned == before
    plan.advance(0.0, stop=True)
    assert plan.planning_done
    assert plan.pending <= 0.5 + 1e-9


@pytest.mark.parametrize("progress", [-0.01, 1.0, math.inf, math.nan])
def test_invalid_progress_is_rejected(progress):
    plan = ContinuousEPlan(3.0, 100.0, 30.0, 0.5)
    plan.advance(0.0)
    with pytest.raises(ValueError):
        plan.advance(progress)


def test_regressing_progress_is_rejected():
    plan = ContinuousEPlan(3.0, 100.0, 30.0, 0.5)
    plan.advance(0.0)
    plan.advance(plan.planned)
    with pytest.raises(ValueError):
        plan.advance(0.0)


@pytest.mark.parametrize(
    "params",
    [
        (0.0, 100.0, 30.0, 0.5),
        (3.0, 1.0, 30.0, 0.5),
        (3.0, 100.0, 0.1, 0.5),
        (3.0, 100.0, 30.0, 0.5, 0.1),
    ],
)
def test_invalid_or_insufficient_braking_budget(params):
    with pytest.raises(ValueError):
        ContinuousEPlan(*params)
