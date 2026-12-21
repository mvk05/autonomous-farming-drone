from drone_control.mission_guard import (
    MissionGuardNode,
    SCAN_STALE_TIMEOUT_S,
    closest_forward_obstacle_cm,
    closest_rear_obstacle_cm,
    closest_obstacle_in_cone_cm,
)
from drone_control.obstacle_bridge import OBSTACLE_MAX_DISTANCE_M, OBSTACLE_SECTOR_COUNT

NO_OBSTACLE_CM = int(OBSTACLE_MAX_DISTANCE_M * 100) + 1


def clear_sectors():
    return [NO_OBSTACLE_CM] * OBSTACLE_SECTOR_COUNT


def test_all_clear_returns_no_obstacle_sentinel():
    assert closest_forward_obstacle_cm(clear_sectors()) == NO_OBSTACLE_CM


def test_obstacle_directly_ahead_is_detected():
    sectors = clear_sectors()
    sectors[0] = 150  # 1.5m, straight ahead
    assert closest_forward_obstacle_cm(sectors) == 150


def test_obstacle_within_cone_but_off_center_is_detected():
    sectors = clear_sectors()
    # 25 degrees to the side, within the 30-degree half-width cone -> sector 5 (25/5)
    sectors[5] = 200
    assert closest_forward_obstacle_cm(sectors) == 200


def test_obstacle_outside_cone_is_ignored():
    sectors = clear_sectors()
    # 90 degrees to the side, well outside the 30-degree cone -> sector 18 (90/5)
    sectors[18] = 50
    assert closest_forward_obstacle_cm(sectors) == NO_OBSTACLE_CM


def test_cone_wraps_correctly_around_zero_boundary():
    sectors = clear_sectors()
    # -25 degrees (25 degrees to the other side) wraps to sector 71 (355-360 range)
    sectors[71] = 180
    assert closest_forward_obstacle_cm(sectors) == 180


def test_closest_of_multiple_obstacles_in_cone_wins():
    sectors = clear_sectors()
    sectors[0] = 300
    sectors[1] = 120
    sectors[71] = 250
    assert closest_forward_obstacle_cm(sectors) == 120


# --- rear cone (two-lidar coverage) ---

def test_obstacle_directly_behind_is_detected_by_rear_cone_not_forward():
    sectors = clear_sectors()
    sectors[36] = 90  # 180 degrees -- directly behind
    assert closest_rear_obstacle_cm(sectors) == 90
    assert closest_forward_obstacle_cm(sectors) == NO_OBSTACLE_CM


def test_obstacle_ahead_is_not_seen_by_rear_cone():
    sectors = clear_sectors()
    sectors[0] = 90
    assert closest_rear_obstacle_cm(sectors) == NO_OBSTACLE_CM


def test_rear_cone_wraps_correctly_around_its_own_center():
    sectors = clear_sectors()
    # 155 degrees -- 25 degrees off dead-behind (180), within the 30-degree
    # half-width cone centered on the rear -> sector 31 (155/5).
    sectors[31] = 175
    assert closest_rear_obstacle_cm(sectors) == 175


def test_closest_obstacle_in_cone_cm_with_center_zero_matches_forward_helper():
    sectors = clear_sectors()
    sectors[2] = 220
    assert closest_obstacle_in_cone_cm(sectors, center_deg=0.0) == closest_forward_obstacle_cm(sectors)


# --- staleness fail-safe (regression tests for the watchdog added on review) ---
#
# Constructed via object.__new__ to set only the attributes _scan_is_stale()
# actually reads, rather than going through Node.__init__ / rclpy / the
# background MAVSDK connection thread.

def _bare_guard(last_front_scan_monotonic, last_rear_scan_monotonic=None):
    guard = object.__new__(MissionGuardNode)
    guard._last_front_scan_monotonic = last_front_scan_monotonic
    guard._last_rear_scan_monotonic = (
        last_front_scan_monotonic if last_rear_scan_monotonic is None else last_rear_scan_monotonic
    )
    return guard


def test_no_scan_ever_received_is_not_considered_stale():
    # Distinct from "stale": this is "no data yet", handled separately by
    # the None check in _mavsdk_main before _scan_is_stale() is even called.
    guard = _bare_guard(None, None)
    assert guard._scan_is_stale() is False


def test_recent_scans_from_both_sensors_are_not_stale():
    import time
    guard = _bare_guard(time.monotonic(), time.monotonic())
    assert guard._scan_is_stale() is False


def test_old_scan_from_either_sensor_alone_is_stale():
    import time
    fresh = time.monotonic()
    old = time.monotonic() - (SCAN_STALE_TIMEOUT_S + 1.0)

    assert _bare_guard(old, fresh)._scan_is_stale() is True
    assert _bare_guard(fresh, old)._scan_is_stale() is True
    assert _bare_guard(old, old)._scan_is_stale() is True


def test_mission_guard_decision_pauses_on_transition_into_too_close():
    from drone_control.mission_guard import mission_guard_decision
    action, paused, is_new = mission_guard_decision(too_close=True, stale=False, paused_by_guard=False)
    assert action == 'pause'
    assert paused is True
    assert is_new is True


def test_mission_guard_decision_keeps_pausing_every_poll_while_still_too_close():
    # Regression test: reproduced live against PX4 SITL -- an obstacle
    # present before the mission actually starts leaves pause_mission()
    # with nothing to pause, but the old code only ever issued it once (on
    # the transition) and then trusted its own latch forever after, so the
    # mission flew straight through once it started. Must keep re-issuing
    # 'pause' every poll while still blocked, not just on the transition.
    from drone_control.mission_guard import mission_guard_decision
    action, paused, is_new = mission_guard_decision(too_close=True, stale=False, paused_by_guard=True)
    assert action == 'pause'
    assert paused is True
    assert is_new is False  # already logged this transition, don't log again


def test_mission_guard_decision_resumes_once_on_clear_after_being_paused():
    from drone_control.mission_guard import mission_guard_decision
    action, paused, is_new = mission_guard_decision(too_close=False, stale=False, paused_by_guard=True)
    assert action == 'resume'
    assert paused is False
    assert is_new is True


def test_mission_guard_decision_does_nothing_when_clear_and_never_paused():
    from drone_control.mission_guard import mission_guard_decision
    action, paused, is_new = mission_guard_decision(too_close=False, stale=False, paused_by_guard=False)
    assert action == 'none'
    assert paused is False


def test_mission_guard_decision_stale_scan_pauses_even_if_not_too_close():
    from drone_control.mission_guard import mission_guard_decision
    action, paused, is_new = mission_guard_decision(too_close=False, stale=True, paused_by_guard=False)
    assert action == 'pause'
    assert paused is True


def test_mission_guard_decision_never_resumes_on_stale_data_even_if_previously_paused():
    from drone_control.mission_guard import mission_guard_decision
    action, paused, is_new = mission_guard_decision(too_close=False, stale=True, paused_by_guard=True)
    assert action == 'pause'
    assert paused is True
