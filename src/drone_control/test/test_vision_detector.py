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


def test_detect_stress_falls_back_to_classical_when_no_model_configured():
    import drone_control.vision_detector as vd
    assert vd._get_yolo_model() is None  # default: STRESS_MODEL_WEIGHTS_PATH unset


def test_detect_stress_falls_back_when_configured_weights_file_is_missing(monkeypatch):
    import drone_control.vision_detector as vd
    monkeypatch.setattr(vd, "STRESS_MODEL_WEIGHTS_PATH", "/nonexistent/weights.pt")
    monkeypatch.setattr(vd, "_yolo_model", None)
    monkeypatch.setattr(vd, "_yolo_load_attempted", False)

    assert vd._get_yolo_model() is None
    # Falls through to the classical detector -- same result as with no
    # model configured at all, never raises.
    frame = make_frame()
    assert detect_stress(frame) == []


def test_detect_stress_yolo_adapts_boxes_to_the_classical_detection_shape():
    """Exercises _detect_stress_yolo's box->dict adaptation directly with a
    fake model object, since no real trained weights exist to load a real
    YOLO model in this test environment (see vision_detector.py's module
    docstring)."""
    import numpy as np
    from drone_control.vision_detector import _detect_stress_yolo

    class _FakeBox:
        def __init__(self, xyxy, conf):
            self.xyxy = [np.array(xyxy, dtype=np.float32)]
            self.conf = [conf]

    class _FakeResult:
        def __init__(self, boxes):
            self.boxes = boxes

    class _FakeModel:
        def __init__(self, boxes):
            self._boxes = boxes

        def __call__(self, frame, verbose=False):
            return [_FakeResult(self._boxes)]

    model = _FakeModel([
        _FakeBox((10, 20, 30, 60), conf=0.9),   # above YOLO_MIN_CONFIDENCE
        _FakeBox((0, 0, 5, 5), conf=0.1),        # below threshold -- excluded
    ])

    detections = _detect_stress_yolo(make_frame(), model)

    assert len(detections) == 1
    assert detections[0]["pixel_x"] == 20   # (10+30)/2
    assert detections[0]["pixel_y"] == 40   # (20+60)/2
    assert detections[0]["area_px"] == 20 * 40
    assert detections[0]["severity"] == 0.9
