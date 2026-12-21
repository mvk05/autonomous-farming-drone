"""Unit tests for battery_guard's pure decision logic (battery_guard_action).

No live/fake MAVSDK connection needed -- the whole policy is a pure function
of (remaining_pct, in_air, warned, triggered). The connection/action-calling
side was separately verified live against PX4 SITL (see battery_guard.py's
module docstring).
"""

from drone_control.battery_guard import (
    battery_guard_action,
    CRITICAL_BATTERY_REMAINING_PERCENT,
    WARNING_BATTERY_REMAINING_PERCENT,
)


def test_healthy_battery_in_flight_does_nothing():
    action, warned, triggered = battery_guard_action(80.0, True, False, False)
    assert action == 'none'
    assert warned is False
    assert triggered is False


def test_crossing_warning_threshold_warns_once():
    action, warned, triggered = battery_guard_action(
        WARNING_BATTERY_REMAINING_PERCENT - 1, True, False, False,
    )
    assert action == 'warn'
    assert warned is True
    assert triggered is False

    # Second poll at the same level must not warn again.
    action2, warned2, triggered2 = battery_guard_action(
        WARNING_BATTERY_REMAINING_PERCENT - 1, True, warned, triggered,
    )
    assert action2 == 'none'
    assert warned2 is True


def test_crossing_critical_threshold_triggers_rtl():
    action, warned, triggered = battery_guard_action(
        CRITICAL_BATTERY_REMAINING_PERCENT - 1, True, True, False,
    )
    assert action == 'rtl'
    assert triggered is True


def test_rtl_only_triggers_once_even_if_battery_keeps_dropping():
    # Already triggered -- must not call return_to_launch() again even as
    # the battery keeps dropping toward zero.
    action, warned, triggered = battery_guard_action(2.0, True, True, True)
    assert action == 'none'
    assert triggered is True


def test_on_ground_never_triggers_regardless_of_battery_level():
    # A drone sitting on the ground at 5% battery (e.g. after landing) must
    # not trigger a spurious RTL.
    action, warned, triggered = battery_guard_action(5.0, False, False, False)
    assert action == 'none'
    assert warned is False
    assert triggered is False


def test_landing_resets_latches_for_the_next_flight():
    # Previously triggered mid-flight; once back on the ground, latches must
    # reset so a subsequent flight on the same connection is monitored fresh.
    action, warned, triggered = battery_guard_action(100.0, False, True, True)
    assert action == 'none'
    assert warned is False
    assert triggered is False


def test_exactly_at_critical_threshold_does_not_trigger_rtl():
    # Strict less-than: the boundary value itself is still acceptable and
    # must not trigger RTL (it's still below the warning threshold too, so
    # this correctly produces a 'warn', not 'none' or 'rtl').
    action, warned, triggered = battery_guard_action(
        CRITICAL_BATTERY_REMAINING_PERCENT, True, False, False,
    )
    assert action == 'warn'
    assert triggered is False
