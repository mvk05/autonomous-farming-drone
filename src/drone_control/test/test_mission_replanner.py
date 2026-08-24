import json
import os
import tempfile

from mavsdk.mission import MissionItem

from drone_control.mission_replanner import (
    REPLAN_ALTITUDE_M,
    build_replan_mission_plan,
    load_flagged_cells,
)

FLAGGED_CELLS = [
    {"lat": 47.397742, "lon": 8.545594, "count": 3, "avg_severity": 0.8, "max_severity": 0.9},
    {"lat": 47.398000, "lon": 8.546000, "count": 2, "avg_severity": 0.6, "max_severity": 0.7},
]


def test_build_replan_mission_plan_has_one_item_per_flagged_cell():
    plan = build_replan_mission_plan(FLAGGED_CELLS)
    assert len(plan.mission_items) == len(FLAGGED_CELLS)


def test_replan_items_target_flagged_coordinates_and_take_a_photo():
    plan = build_replan_mission_plan(FLAGGED_CELLS)
    for item, cell in zip(plan.mission_items, FLAGGED_CELLS):
        assert item.latitude_deg == cell["lat"]
        assert item.longitude_deg == cell["lon"]
        assert item.relative_altitude_m == REPLAN_ALTITUDE_M
        assert item.camera_action == MissionItem.CameraAction.TAKE_PHOTO
        assert item.is_fly_through is False


def test_load_flagged_cells_returns_empty_list_when_no_map_file():
    assert load_flagged_cells("/tmp/definitely_does_not_exist_health_map.json") == []


def test_load_flagged_cells_reads_and_reflags_from_disk():
    payload = json.dumps({
        "origin": {"lat": 47.397742, "lon": 8.545594},
        "cell_size_m": 2.0,
        "cells": [
            {"cell_x": 0, "cell_y": 0, "count": 3, "max_severity": 0.9, "total_severity": 2.7},
            {"cell_x": 5, "cell_y": 5, "count": 1, "max_severity": 0.9, "total_severity": 0.9},
        ],
    })
    with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
        f.write(payload)
        path = f.name

    try:
        flagged = load_flagged_cells(path)
        # Only the count=3 cell clears MIN_DETECTIONS_TO_FLAG; the count=1 cell doesn't.
        assert len(flagged) == 1
        assert flagged[0]["count"] == 3
    finally:
        os.unlink(path)
