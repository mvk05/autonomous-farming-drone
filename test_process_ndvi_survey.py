"""Tests for process_ndvi_survey.py -- the dual-camera NDVI counterpart of
process_survey.py's regression coverage. Before this script existed, nothing
in this codebase connected ndvi_pipeline.py's output to
FieldHealthMap/mission_replanner.py at all; this checks that connection
actually works, including the low_confidence propagation when a frame's
NIR/red alignment falls back.
"""

import json
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import process_ndvi_survey  # noqa: E402

from drone_control.mission_replanner import load_flagged_cells  # noqa: E402

LAT0, LON0 = 47.397742, 8.545594


def _write_frame_pair(survey_dir, index, lat, lon, red_bg=50, nir_bg=200, patch=None):
    """red_bg/nir_bg chosen so background NDVI = (200-50)/250 = 0.6 (healthy,
    above NDVI_STRESS_THRESHOLD); patch, if given, uses values that put NDVI
    well below threshold (stressed)."""
    red = np.full((200, 200), red_bg, dtype=np.uint8)
    nir = np.full((200, 200), nir_bg, dtype=np.uint8)
    if patch:
        x, y, w, h = patch
        red[y:y + h, x:x + w] = 150
        nir[y:y + h, x:x + w] = 170  # ndvi = 20/320 = 0.0625, stressed

    stem = os.path.join(survey_dir, f"frame_{index:03d}")
    cv2.imwrite(stem + "_red.jpg", red)
    cv2.imwrite(stem + "_nir.jpg", nir)
    with open(stem + ".json", "w") as f:
        json.dump({"frame_index": index, "latitude": lat, "longitude": lon}, f)


@pytest.fixture
def isolated_field_map_path(tmp_path, monkeypatch):
    fake_path = str(tmp_path / "health_map.json")
    monkeypatch.setattr(process_ndvi_survey, "FIELD_MAP_PATH", fake_path)
    monkeypatch.setattr(process_ndvi_survey, "OUTPUT_DIR", str(tmp_path / "archive"))
    os.makedirs(str(tmp_path / "archive"), exist_ok=True)
    return fake_path


def test_process_ndvi_survey_writes_a_field_map_mission_replanner_can_read(
    tmp_path, isolated_field_map_path,
):
    survey_dir = tmp_path / "ndvi_survey1"
    survey_dir.mkdir()

    for i in range(3):
        _write_frame_pair(str(survey_dir), i, LAT0, LON0, patch=(80, 80, 40, 30))
    _write_frame_pair(str(survey_dir), 3, LAT0 + 0.01, LON0 + 0.01)  # healthy, elsewhere

    result_path = process_ndvi_survey.process_ndvi_survey(str(survey_dir))

    assert result_path == isolated_field_map_path
    flagged = load_flagged_cells(isolated_field_map_path)
    assert len(flagged) == 1
    assert flagged[0]["count"] == 3
    assert flagged[0]["all_low_confidence"] is False


def test_process_ndvi_survey_with_no_stress_flags_nothing(tmp_path, isolated_field_map_path):
    survey_dir = tmp_path / "ndvi_survey_healthy"
    survey_dir.mkdir()
    for i in range(2):
        _write_frame_pair(str(survey_dir), i, LAT0, LON0)

    process_ndvi_survey.process_ndvi_survey(str(survey_dir))

    assert load_flagged_cells(isolated_field_map_path) == []


def test_process_ndvi_survey_propagates_low_confidence_when_alignment_falls_back(
    tmp_path, isolated_field_map_path, monkeypatch,
):
    survey_dir = tmp_path / "ndvi_survey_degraded"
    survey_dir.mkdir()
    for i in range(2):
        _write_frame_pair(str(survey_dir), i, LAT0, LON0, patch=(80, 80, 40, 30))

    # Force the alignment step to report a fallback for every frame, the way
    # a real low-texture/exposure-mismatched pair would -- deterministic,
    # rather than depending on ECC's real numerical convergence behavior.
    def fake_align(red_gray, nir_gray):
        return nir_gray, False

    monkeypatch.setattr(process_ndvi_survey, "align_nir_to_red", fake_align)

    process_ndvi_survey.process_ndvi_survey(str(survey_dir))

    flagged = load_flagged_cells(isolated_field_map_path)
    assert len(flagged) == 1
    assert flagged[0]["low_confidence_count"] == 2
    assert flagged[0]["all_low_confidence"] is True
