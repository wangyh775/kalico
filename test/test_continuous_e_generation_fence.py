from contextlib import nullcontext
from unittest.mock import Mock

import pytest

from klippy.extras.continuous_e_plan import Segment
from klippy.extras.continuous_e_queue import ContinuousEQueue
from klippy.extras.motion_queuing import PrinterMotionQueuing


def make_motion_queue():
    mq = PrinterMotionQueuing.__new__(PrinterMotionQueuing)
    mq.last_flush_time = mq.last_step_gen_time = 10.0
    mq.kin_flush_delay = 0.02
    mq.flush_callbacks = [Mock()]
    mq.reactor = Mock()
    mq.reactor.assert_no_pause.return_value = nullcontext()
    mq.can_pause = True
    mq.clear_history_time = 0.0
    mq.steppersyncmgr = object()
    mq.steppersyncmgr_gen_steps = Mock(return_value=0)
    mq.trapqs = []
    mq._continuous_e_fence = ContinuousEQueue(
        10.0, 25.0, 3.0, 100.0, 0.02
    )
    mq._continuous_e_fence.append(Segment(0.0, 0.0, 100.0, 0.03))
    return mq


def test_fence_blocks_before_callbacks_or_step_generation():
    mq = make_motion_queue()
    with pytest.raises(ValueError, match="outside committed E horizon"):
        mq._advance_flush_time(10.02, 10.02)
    mq.flush_callbacks[0].assert_not_called()
    mq.steppersyncmgr_gen_steps.assert_not_called()
    assert mq.last_step_gen_time == 10.0
    mq._advance_flush_time(10.0, 10.01)
    mq.steppersyncmgr_gen_steps.assert_called_once()
    assert mq.last_step_gen_time == 10.01


def test_fence_checks_effective_generation_not_only_request():
    mq = make_motion_queue()
    mq.last_flush_time = 10.025
    with pytest.raises(ValueError, match="outside committed E horizon"):
        mq._advance_flush_time(10.0, 10.0)
    mq.steppersyncmgr_gen_steps.assert_not_called()


def test_scan_window_change_invalidates_fence():
    mq = make_motion_queue()
    mq.kin_flush_delay = 0.03
    with pytest.raises(RuntimeError, match="scan window increased"):
        mq._advance_flush_time(10.0, 10.0)
    assert mq._continuous_e_fence.invalid
    mq.steppersyncmgr_gen_steps.assert_not_called()


def test_ordinary_generation_unchanged_without_fence():
    mq = make_motion_queue()
    mq._continuous_e_fence = None
    mq._advance_flush_time(10.0, 11.0)
    mq.steppersyncmgr_gen_steps.assert_called_once()
    assert mq.last_step_gen_time == 11.0
