"""Tests for process_survey.py.

Regression coverage for the review finding that process_survey.py
reimplemented crop-stress detection and cell aggregation independently of
drone_control.vision_detector/health_mapper, with different thresholds, and
wrote its output to a path/shape mission_replanner.py never actually reads
-- so a batch-processed survey's flagged zones never reached the replan
step. This checks process_survey() now writes FIELD_MAP_PATH in the same
shape health_mapper.FieldHealthMap uses, and that mission_replanner.py's own
loader can read it back and flag the same zones.
"""

import json
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import process_survey  # noqa: E402

from drone_control.mission_replanner import load_flagged_cells  # noqa: E402

LAT0, LON0 = 47.397742, 8.545594
HEALTHY_GREEN_BGR = (40, 160, 40)
STRESSED_YELLOW_BGR = (40, 200, 200)


def _write_frame(survey_dir, index, lat, lon, bgr, patch=None):
    frame = np.zeros((200, 200, 3), dtype=np.uint8)
    frame[:, :] = bgr
    if patch:
        x, y, w, h = patch
        frame[y:y + h, x:x + w] = STRESSED_YELLOW_BGR
    img_path = os.path.join(survey_dir, f"frame_{index:03d}.jpg")
    cv2.imwrite(img_path, frame)
    meta_path = os.path.join(survey_dir, f"frame_{index:03d}.json")
    with open(meta_path, "w") as f:
        json.dump({
            "frame_index": index, "latitude": lat, "longitude": lon,
            "altitude_m": 20.0,
        }, f)


@pytest.fixture
def isolated_field_map_path(tmp_path, monkeypatch):
    fake_path = str(tmp_path / "health_map.json")
    monkeypatch.setattr(process_survey, "FIELD_MAP_PATH", fake_path)
    monkeypatch.setattr(process_survey, "OUTPUT_DIR", str(tmp_path / "archive"))
    os.makedirs(str(tmp_path / "archive"), exist_ok=True)
    return fake_path


def test_process_survey_writes_a_field_map_mission_replanner_can_read(
    tmp_path, isolated_field_map_path,
):
    survey_dir = tmp_path / "survey1"
    survey_dir.mkdir()

    # Same stressed patch repeated at the same spot across 3 frames so it
    # clears health_mapper's MIN_DETECTIONS_TO_FLAG (2) and
    # MIN_SEVERITY_TO_FLAG (0.5) thresholds.
    for i in range(3):
        _write_frame(
            str(survey_dir), i, LAT0, LON0, HEALTHY_GREEN_BGR,
            patch=(80, 80, 40, 30),
        )
    # One clean healthy frame elsewhere -- should not be flagged.
    _write_frame(str(survey_dir), 3, LAT0 + 0.01, LON0 + 0.01, HEALTHY_GREEN_BGR)

    result_path = process_survey.process_survey(str(survey_dir))

    assert result_path == isolated_field_map_path
    assert os.path.exists(isolated_field_map_path)

    # mission_replanner.py's own loader -- this is the actual consumer that
    # was previously never wired up to this script's output at all.
    flagged = load_flagged_cells(isolated_field_map_path)
    assert len(flagged) == 1
    assert flagged[0]["count"] == 3
    assert abs(flagged[0]["lat"] - LAT0) < 0.001
    assert abs(flagged[0]["lon"] - LON0) < 0.001


def test_process_survey_with_no_stress_flags_nothing(tmp_path, isolated_field_map_path):
    survey_dir = tmp_path / "survey_healthy"
    survey_dir.mkdir()
    for i in range(2):
        _write_frame(str(survey_dir), i, LAT0, LON0, HEALTHY_GREEN_BGR)

    process_survey.process_survey(str(survey_dir))

    flagged = load_flagged_cells(isolated_field_map_path)
    assert flagged == []
