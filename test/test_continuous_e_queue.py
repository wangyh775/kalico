import math

import pytest

from klippy import chelper
from klippy.extras.continuous_e_plan import ContinuousEPlan, Segment
from klippy.extras.continuous_e_queue import ContinuousEQueue


def make_queue():
    return ContinuousEQueue(10.0, 25.0, 3.0, 100.0, 0.02)


def test_real_c_trapq_accel_cruise_decel():
    queue = make_queue()
    segments = [
        Segment(0.0, 0.0, 100.0, 0.03),
        Segment(0.045, 3.0, 0.0, 0.1),
        Segment(0.345, 3.0, -100.0, 0.03),
    ]
    for segment in segments:
        queue.append(segment)
    queue.seal()
    ffi, lib = chelper.get_ffi()
    lib.trapq_finalize_moves(queue.trapq, queue.end_time + 1.0, 0.0)
    rows = ffi.new("struct pull_move[8]")
    count = lib.trapq_extract_old(queue.trapq, rows, 8, 10.0, 11.0)
    # trapq history is returned newest first.
    assert count == 3
    moves = list(reversed([rows[i] for i in range(count)]))
    t = 10.0
    for move, segment in zip(moves, segments):
        assert move.print_time == pytest.approx(t)
        assert move.move_t == pytest.approx(segment.duration)
        assert move.start_x == pytest.approx(25.0 + segment.start_distance)
        assert move.start_v == pytest.approx(segment.start_velocity)
        assert move.accel == pytest.approx(segment.acceleration)
        assert (move.x_r, move.y_r, move.z_r) == (1.0, 0.0, 0.0)
        t += segment.duration
    end = moves[-1]
    assert (
        end.start_x
        + end.start_v * end.move_t
        + 0.5 * end.accel * end.move_t**2
    ) == pytest.approx(25.39)
    assert queue.end_time == pytest.approx(t)
    assert queue.velocity == pytest.approx(0.0)


def test_generation_horizon_includes_forward_scan_reserve():
    queue = make_queue()
    queue.append(Segment(0.0, 0.0, 100.0, 0.03))
    assert queue.generation_horizon == pytest.approx(10.01)
    queue.authorize_generation(10.01)
    with pytest.raises(ValueError):
        queue.authorize_generation(10.03)
    with pytest.raises(RuntimeError):
        queue.seal()
    queue.append(Segment(0.045, 3.0, -100.0, 0.03))
    assert queue.generation_horizon == pytest.approx(10.04)
    queue.seal()
    assert queue.generation_horizon == pytest.approx(10.08)
    queue.authorize_generation(10.08)
    with pytest.raises(ValueError):
        queue.authorize_generation(10.081)
    with pytest.raises(ValueError):
        queue.authorize_generation(10.01)
    with pytest.raises(RuntimeError):
        queue.append(Segment(0.09, 0.0, 100.0, 0.01))


@pytest.mark.parametrize(
    "segment",
    [
        Segment(0.1, 0.0, 100.0, 0.01),
        Segment(0.0, 1.0, 0.0, 0.01),
        Segment(0.0, 0.0, 100.0, 0.0),
        Segment(0.0, 0.0, 101.0, 0.01),
        Segment(0.0, 0.0, -100.0, 0.01),
        Segment(0.0, 0.0, 100.0, 0.04),
        Segment(0.0, 0.0, math.nan, 0.01),
    ],
)
def test_reject_invalid_segment_without_advancing_queue(segment):
    queue = make_queue()
    with pytest.raises(ValueError):
        queue.append(segment)
    assert queue.end_time == queue.start_time
    assert queue.distance == queue.velocity == 0.0


@pytest.mark.parametrize("cancel_at", [1, 4, 20, 80])
def test_streaming_planner_to_real_queue(cancel_at):
    queue = make_queue()
    plan = ContinuousEPlan(3.0, 100.0, 30.0, 0.5)
    for i in range(200):
        segment = plan.advance(
            max(plan.executed, plan.planned - 0.12), stop=i >= cancel_at
        )
        if segment is not None:
            queue.append(segment)
            queue.authorize_generation(queue.generation_horizon)
            assert queue.distance == pytest.approx(plan.planned)
            assert queue.velocity == pytest.approx(plan.velocity)
        if plan.planning_done:
            break
    assert plan.planning_done
    queue.seal()
    assert queue.velocity == 0.0
    assert queue.distance <= 30.0
    assert queue.end_time == pytest.approx(queue.start_time + plan.elapsed)
    assert queue.generation_horizon == pytest.approx(
        queue.end_time + queue.scan_delay
    )


def test_invalidated_queue_cannot_authorize_or_append():
    queue = make_queue()
    queue.invalidate()
    with pytest.raises(RuntimeError):
        queue.authorize_generation(9.99)
    with pytest.raises(RuntimeError):
        queue.append(Segment(0.0, 0.0, 100.0, 0.01))
    with pytest.raises(RuntimeError):
        queue.seal()
