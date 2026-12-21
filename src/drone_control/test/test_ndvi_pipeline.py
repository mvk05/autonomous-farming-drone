"""Tests for drone_control.ndvi_pipeline, in particular the align_nir_to_red
ECC-failure fallback added after a crash was reproduced during review (ECC
doesn't converge on some real NIR/red pairs -- see align_nir_to_red's
docstring)."""

import numpy as np

from drone_control.ndvi_pipeline import align_nir_to_red, compute_ndvi, ndvi_to_heatmap, detect_stress_ndvi


def test_compute_ndvi_vegetation_like_pixel_is_strongly_positive():
    red = np.array([[10]], dtype=np.uint8)
    nir = np.array([[250]], dtype=np.uint8)
    ndvi = compute_ndvi(red, nir)
    assert ndvi[0, 0] > 0.8


def test_compute_ndvi_handles_zero_zero_without_crashing_or_nan():
    red = np.zeros((1, 1), dtype=np.uint8)
    nir = np.zeros((1, 1), dtype=np.uint8)
    ndvi = compute_ndvi(red, nir)
    assert np.isfinite(ndvi).all()


def test_ndvi_to_heatmap_produces_bgr_image():
    ndvi = np.array([[-1.0, 0.0, 1.0]], dtype=np.float32)
    heatmap = ndvi_to_heatmap(ndvi)
    assert heatmap.shape == (1, 3, 3)
    assert heatmap.dtype == np.uint8


def test_align_nir_to_red_succeeds_on_a_clean_shifted_pair():
    red = np.zeros((120, 120), dtype=np.uint8)
    red[30:90, 30:90] = 200
    # same square, shifted slightly -- enough texture/overlap for ECC to converge
    nir = np.zeros((120, 120), dtype=np.uint8)
    nir[33:93, 33:93] = 200

    aligned, ok = align_nir_to_red(red, nir)
    assert aligned.shape == red.shape
    assert ok is True


def test_align_nir_to_red_falls_back_instead_of_raising_when_ecc_cannot_converge():
    # Flat, featureless images -- ECC has nothing to correlate against and
    # cannot converge. Before the fix, this raised cv2.error and crashed the
    # whole batch; now it must fall back cleanly instead.
    red = np.zeros((50, 50), dtype=np.uint8)
    nir = np.zeros((50, 50), dtype=np.uint8)

    aligned, ok = align_nir_to_red(red, nir)
    assert ok is False
    assert aligned.shape == red.shape


def test_detect_stress_ndvi_finds_a_low_ndvi_region():
    ndvi = np.full((100, 100), 0.6, dtype=np.float32)   # healthy background
    ndvi[30:70, 30:70] = 0.05                            # stressed patch, well below threshold

    detections = detect_stress_ndvi(ndvi, aligned_ok=True)

    assert len(detections) == 1
    assert detections[0]["low_confidence"] is False
    assert 0.0 < detections[0]["severity"] <= 1.0


def test_detect_stress_ndvi_flags_low_confidence_when_alignment_fell_back():
    ndvi = np.full((100, 100), 0.6, dtype=np.float32)
    ndvi[30:70, 30:70] = 0.05

    detections = detect_stress_ndvi(ndvi, aligned_ok=False)

    assert len(detections) == 1
    assert detections[0]["low_confidence"] is True


def test_detect_stress_ndvi_healthy_field_has_no_detections():
    ndvi = np.full((100, 100), 0.6, dtype=np.float32)
    assert detect_stress_ndvi(ndvi, aligned_ok=True) == []


def test_detect_stress_ndvi_small_patch_below_area_floor_is_ignored():
    ndvi = np.full((100, 100), 0.6, dtype=np.float32)
    ndvi[10:15, 10:15] = 0.05  # 25px^2, well under MIN_NDVI_STRESS_AREA_PX
    assert detect_stress_ndvi(ndvi, aligned_ok=True) == []
