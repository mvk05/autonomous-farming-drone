"""Regression tests for preflight.check_battery's percent/fraction handling.

No test_preflight.py existed before this -- that's exactly how the
remaining_percent unit bug (fraction vs. percent) shipped unnoticed; see
preflight.check_battery's comment for the bug itself.
"""

import asyncio

from drone_control import preflight


class _FakeBattery:
    def __init__(self, remaining_percent: float):
        self.remaining_percent = remaining_percent  # MAVSDK convention: 0.0-1.0 fraction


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
    # 0.8 == 80% charged, well above the 30% reserve floor
    result = _check_battery(0.8)
    assert result.passed is True
    assert result.detail == "remaining=80%"


def test_low_battery_fails():
    # 0.1 == 10% charged, below the 30% reserve floor
    result = _check_battery(0.1)
    assert result.passed is False
    assert result.detail == "remaining=10%"


def test_exactly_at_threshold_passes():
    result = _check_battery(preflight.MIN_BATTERY_REMAINING_PERCENT / 100.0)
    assert result.passed is True


def test_full_battery_passes():
    # Regression check for the original bug: remaining_percent=1.0 (100%
    # charged) must pass -- under the old buggy comparison
    # (remaining_percent >= 30.0) even a full battery could never pass.
    result = _check_battery(1.0)
    assert result.passed is True
    assert result.detail == "remaining=100%"
