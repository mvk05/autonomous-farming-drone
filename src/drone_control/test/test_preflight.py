"""Regression tests for preflight.check_battery's percent handling.

No test_preflight.py existed before this -- that's exactly how the original
remaining_percent unit bug shipped unnoticed; see preflight.check_battery's
comment for the bug itself and its history.

Battery.remaining_percent is on a 0-100 scale, per MAVSDK's own
telemetry.proto ("Estimated battery remaining (range: 0 to 100)") and
confirmed directly against a live PX4 SITL instance. An earlier version of
this test (and the code it covered) assumed a 0.0-1.0 fraction instead --
that assumption was wrong and, combined with a "fix" that multiplied by 100,
made the real check report nonsense percentages and pass unconditionally.
"""

import asyncio

from drone_control import preflight


class _FakeBattery:
    def __init__(self, remaining_percent: float):
        self.remaining_percent = remaining_percent  # 0-100 scale


class _FakeDrone:
    def __init__(self, remaining_percent: float):
        self.telemetry = self._Telemetry(remaining_percent)

    class _Telemetry:
        def __init__(self, remaining_percent: float):
            self._remaining_percent = remaining_percent

        async def battery(self):
            yield _FakeBattery(self._remaining_percent)


def _check_battery(remaining_percent: float) -> preflight.PreflightResult:
    return asyncio.run(preflight.check_battery(_FakeDrone(remaining_percent)))


def test_healthy_battery_passes():
    result = _check_battery(80.0)
    assert result.passed is True
    assert result.detail == "remaining=80%"


def test_low_battery_fails():
    result = _check_battery(10.0)
    assert result.passed is False
    assert result.detail == "remaining=10%"


def test_exactly_at_threshold_passes():
    result = _check_battery(preflight.MIN_BATTERY_REMAINING_PERCENT)
    assert result.passed is True


def test_full_battery_passes():
    result = _check_battery(100.0)
    assert result.passed is True
    assert result.detail == "remaining=100%"


def test_regression_old_fraction_style_value_would_now_correctly_fail():
    # Regression guard for the second version of this bug: if remaining_percent
    # were ever mistakenly multiplied by 100 again, a real near-empty battery
    # (e.g. 5%) would wrongly read as 500% and pass. This must fail.
    result = _check_battery(5.0)
    assert result.passed is False
    assert result.detail == "remaining=5%"
