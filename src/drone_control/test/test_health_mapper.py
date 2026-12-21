from drone_control.health_mapper import (
    FieldHealthMap,
    MIN_DETECTIONS_TO_FLAG,
    cell_center_latlon,
    latlon_to_local_m,
)

ORIGIN_LAT, ORIGIN_LON = 47.397742, 8.545594


def make_detection(lat, lon, severity=0.8):
    return {"severity": severity, "position": {"lat": lat, "lon": lon, "relative_altitude_m": 10.0}}


def test_detection_without_position_is_ignored():
    field_map = FieldHealthMap()
    field_map.add_detection({"severity": 0.9, "position": None})
    assert field_map.cells == {}
    assert field_map.flagged_cells() == []


def test_repeated_detections_in_same_cell_accumulate():
    field_map = FieldHealthMap()
    for _ in range(3):
        field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON, severity=0.9))

    assert len(field_map.cells) == 1
    flagged = field_map.flagged_cells()
    assert len(flagged) == 1
    assert flagged[0]["count"] == 3
    assert flagged[0]["avg_severity"] == 0.9


def test_single_low_count_detection_is_not_flagged():
    field_map = FieldHealthMap()
    field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON, severity=0.9))

    assert len(field_map.cells) == 1
    assert MIN_DETECTIONS_TO_FLAG > 1
    assert field_map.flagged_cells() == []


def test_low_severity_detections_are_not_flagged():
    field_map = FieldHealthMap()
    for _ in range(5):
        field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON, severity=0.1))

    assert field_map.flagged_cells() == []


def test_distant_detections_land_in_different_cells():
    field_map = FieldHealthMap()
    field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON))
    # ~100m north -- well outside the 2m cell size
    north_m, _ = latlon_to_local_m(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT + 0.0009, ORIGIN_LON)
    assert north_m > 50
    field_map.add_detection(make_detection(ORIGIN_LAT + 0.0009, ORIGIN_LON))

    assert len(field_map.cells) == 2


def test_cell_center_roundtrips_close_to_original_position():
    field_map = FieldHealthMap()
    for _ in range(2):
        field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON, severity=0.6))

    flagged = field_map.flagged_cells()
    assert len(flagged) == 1
    # Cell center should be within one cell diagonal of the original detection point.
    assert abs(flagged[0]["lat"] - ORIGIN_LAT) < 0.0001
    assert abs(flagged[0]["lon"] - ORIGIN_LON) < 0.0001


def test_json_roundtrip_contains_expected_shape():
    field_map = FieldHealthMap()
    field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON))
    import json
    payload = json.loads(field_map.to_json())
    assert payload["origin"] == {"lat": ORIGIN_LAT, "lon": ORIGIN_LON}
    assert payload["cell_size_m"] == 2.0
    assert len(payload["cells"]) == 1
    assert payload["cells"][0]["count"] == 1


def test_from_json_reproduces_same_flagged_cells():
    original = FieldHealthMap()
    for _ in range(3):
        original.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON, severity=0.9))

    restored = FieldHealthMap.from_json(original.to_json())

    assert restored.origin == original.origin
    assert restored.flagged_cells() == original.flagged_cells()


def test_low_confidence_detections_are_counted_per_cell():
    field_map = FieldHealthMap()
    field_map.add_detection({**make_detection(ORIGIN_LAT, ORIGIN_LON, 0.9), "low_confidence": True})
    field_map.add_detection({**make_detection(ORIGIN_LAT, ORIGIN_LON, 0.9), "low_confidence": False})
    field_map.add_detection(make_detection(ORIGIN_LAT, ORIGIN_LON, 0.9))  # unset -> defaults False

    flagged = field_map.flagged_cells()
    assert len(flagged) == 1
    assert flagged[0]["low_confidence_count"] == 1
    assert flagged[0]["all_low_confidence"] is False


def test_all_low_confidence_flag_true_when_every_detection_is_degraded():
    field_map = FieldHealthMap()
    for _ in range(2):
        field_map.add_detection({**make_detection(ORIGIN_LAT, ORIGIN_LON, 0.9), "low_confidence": True})

    flagged = field_map.flagged_cells()
    assert flagged[0]["low_confidence_count"] == 2
    assert flagged[0]["all_low_confidence"] is True


def test_from_json_reads_pre_low_confidence_field_map_without_error():
    # A health_map.json written before low_confidence_count existed -- make
    # sure reading it back doesn't KeyError, and defaults to 0/not-flagged.
    import json
    legacy_payload = json.dumps({
        "origin": {"lat": ORIGIN_LAT, "lon": ORIGIN_LON},
        "cell_size_m": 2.0,
        "cells": [{"cell_x": 0, "cell_y": 0, "count": 3, "max_severity": 0.9, "total_severity": 2.7}],
    })
    restored = FieldHealthMap.from_json(legacy_payload)
    flagged = restored.flagged_cells()
    assert len(flagged) == 1
    assert flagged[0]["low_confidence_count"] == 0
    assert flagged[0]["all_low_confidence"] is False
