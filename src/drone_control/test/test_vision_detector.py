import numpy as np

from drone_control.vision_detector import detect_stress

HEALTHY_GREEN_BGR = (40, 160, 40)   # BGR: strong green, matches HEALTHY_HUE_RANGE
STRESSED_YELLOW_BGR = (40, 200, 200)  # BGR: yellow, matches STRESSED_HUE_RANGE


def make_frame(width=200, height=200, bgr=HEALTHY_GREEN_BGR):
    frame = np.zeros((height, width, 3), dtype=np.uint8)
    frame[:, :] = bgr
    return frame


def test_healthy_frame_has_no_detections():
    frame = make_frame()
    assert detect_stress(frame) == []


def test_stress_patch_is_detected_at_correct_location():
    frame = make_frame()
    # Inject a stressed patch clearly above MIN_STRESS_AREA_PX (200), off-center
    # so a wrong centroid would fail the location check.
    patch_x, patch_y, patch_w, patch_h = 120, 40, 40, 30
    frame[patch_y:patch_y + patch_h, patch_x:patch_x + patch_w] = STRESSED_YELLOW_BGR

    detections = detect_stress(frame)

    assert len(detections) == 1
    detection = detections[0]
    assert patch_x <= detection["pixel_x"] <= patch_x + patch_w
    assert patch_y <= detection["pixel_y"] <= patch_y + patch_h
    assert detection["severity"] > 0.9


def test_small_stress_patch_below_area_floor_is_ignored():
    frame = make_frame()
    # 10x10 = 100px, below MIN_STRESS_AREA_PX (200)
    frame[50:60, 50:60] = STRESSED_YELLOW_BGR

    assert detect_stress(frame) == []
