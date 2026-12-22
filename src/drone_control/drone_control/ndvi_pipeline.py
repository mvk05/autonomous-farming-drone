#!/usr/bin/env python3
"""NDVI computation from a red-band image and a NIR-band image.

Camera-agnostic: works with any red/NIR image pair, whether that's a DIY
NoIR + bandpass filter rig or a survey-grade multispectral camera later on.
Capture/trigger code (camera-specific) is not part of this module.

DORMANT ON CURRENT HARDWARE: this vehicle's actual camera is a Waveshare/
Arducam IMX219 CSI module (see HARDWARE.md at the repo root) -- an ordinary
visible-light sensor with no NIR band, not the multispectral camera this
pipeline needs a genuine NIR image from. Nothing currently feeds it live
frames (process_ndvi_survey.py, the one thing that calls it end to end, is a
standalone offline CLI over pre-captured image pairs, not wired into any
running node). The algorithm itself is kept as-is and still tested, since
it's genuinely camera-agnostic -- it just has no real NIR source to run
against on this hardware today. vision_detector.py's classical HSV / YOLOv8
path is what's actually live, and only needs ordinary RGB frames.
"""

# Python 3.8 (ROS2 Foxy's default, matching this vehicle's Jetson Nano --
# see HARDWARE.md) evaluates function annotations eagerly and doesn't support
# subscripting builtin generics (list[dict], tuple[...]) at all -- this file
# uses that syntax below, so it needs its evaluation deferred to stay
# importable on 3.8. Everywhere else already supports it as a no-op.
from __future__ import annotations


import argparse

import cv2
import numpy as np


def _edge_map(gray: np.ndarray) -> np.ndarray:
    """Gradient-magnitude map, used so registration survives contrast flips
    (vegetation is dark in red but bright in NIR, so raw-intensity
    correlation between the two bands can be poor even when well aligned;
    edges still line up in both bands)."""
    gray = gray.astype(np.float32)
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    mag = cv2.magnitude(gx, gy)
    return cv2.normalize(mag, None, 0, 255, cv2.NORM_MINMAX)


def align_nir_to_red(red_gray: np.ndarray, nir_gray: np.ndarray) -> tuple[np.ndarray, bool]:
    """Warp the NIR image onto the red camera's frame.

    Two separate camera bodies never share an optical center, so raw pixels
    won't line up even if both point the same direction. ECC recovers an
    affine warp that maximizes correlation between edge maps of the two
    images, which works regardless of the exact baseline/lens offset.

    Returns (aligned_nir, ok). ECC genuinely fails to converge on real image
    pairs (low texture, exposure mismatch between the two camera bodies,
    large misalignment) -- cv2.findTransformECC raises cv2.error in that
    case. Rather than let one bad frame crash an entire batch run, this
    catches that failure and falls back to the unaligned NIR image resized
    to match, with ok=False so the caller can flag/skip that frame's NDVI
    as unreliable instead of silently trusting a misregistered result.
    """
    warp_matrix = np.eye(2, 3, dtype=np.float32)
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 200, 1e-6)
    try:
        _, warp_matrix = cv2.findTransformECC(
            _edge_map(red_gray),
            _edge_map(nir_gray),
            warp_matrix,
            cv2.MOTION_AFFINE,
            criteria,
        )
    except cv2.error as exc:
        print(f"WARNING: NIR/red alignment (ECC) did not converge ({exc}); "
              f"falling back to an unaligned resize. NDVI for this frame may "
              f"be misregistered -- treat it as lower confidence.")
        resized = cv2.resize(nir_gray, (red_gray.shape[1], red_gray.shape[0]))
        return resized, False

    aligned = cv2.warpAffine(
        nir_gray,
        warp_matrix,
        (red_gray.shape[1], red_gray.shape[0]),
        flags=cv2.INTER_LINEAR + cv2.WARP_INVERSE_MAP,
    )
    return aligned, True


def compute_ndvi(red: np.ndarray, nir: np.ndarray) -> np.ndarray:
    """NDVI = (NIR - RED) / (NIR + RED), in float32 over [-1, 1]."""
    red = red.astype(np.float32)
    nir = nir.astype(np.float32)
    denom = nir + red
    denom[denom == 0] = 1e-6
    return (nir - red) / denom


# NDVI below this is "stressed/non-vegetation" enough to flag; above it reads
# as healthy vegetation. Untuned placeholder -- real crops/soil/lighting need
# a proper threshold pass against ground-truth, same caveat as
# vision_detector's HSV hue ranges.
NDVI_STRESS_THRESHOLD = 0.2
MIN_NDVI_STRESS_AREA_PX = 200


def detect_stress_ndvi(ndvi: np.ndarray, aligned_ok: bool) -> list[dict]:
    """Find low-NDVI (stressed/bare) regions, in the same per-region dict
    shape vision_detector.detect_stress() returns (pixel_x, pixel_y, area_px,
    severity) plus one addition: "low_confidence", set from aligned_ok so a
    detection built from a frame whose NIR/red alignment fell back (see
    align_nir_to_red()) is distinguishable downstream -- FieldHealthMap.
    add_detection() tracks it per-cell so a flagged zone backed entirely by
    degraded-alignment frames can be treated with appropriate skepticism
    before committing a replan flight to it.

    severity is how far below the threshold a region's mean NDVI sits,
    normalized to roughly the same [0, 1] scale detect_stress() uses (0 ==
    right at the threshold, 1 == at or below NDVI of -1).
    """
    stressed_mask = (ndvi < NDVI_STRESS_THRESHOLD).astype(np.uint8) * 255
    contours, _ = cv2.findContours(stressed_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    detections = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < MIN_NDVI_STRESS_AREA_PX:
            continue

        x, y, w, h = cv2.boundingRect(contour)
        # Same convention as vision_detector.detect_stress(): severity is the
        # stressed-pixel fraction of the region's bounding box, not a raw NDVI
        # value -- a solid, uniformly-stressed patch reads close to 1.0.
        bbox_mask = stressed_mask[y:y + h, x:x + w]
        severity = float(np.count_nonzero(bbox_mask)) / float(bbox_mask.size)

        moments = cv2.moments(contour)
        centroid_x = int(moments["m10"] / moments["m00"])
        centroid_y = int(moments["m01"] / moments["m00"])

        detections.append({
            "pixel_x": centroid_x,
            "pixel_y": centroid_y,
            "area_px": float(area),
            "severity": severity,
            "low_confidence": not aligned_ok,
        })

    return detections


def _build_red_green_lut() -> np.ndarray:
    lut = np.zeros((256, 1, 3), dtype=np.uint8)
    for i in range(256):
        t = i / 255.0
        lut[i, 0] = (0, int(255 * t), int(255 * (1 - t)))  # BGR: red -> green
    return lut


_RED_GREEN_LUT = _build_red_green_lut()


def ndvi_to_heatmap(ndvi: np.ndarray) -> np.ndarray:
    """Map NDVI [-1, 1] to a red(stressed)-to-green(healthy) BGR image."""
    normalized = ((ndvi + 1.0) / 2.0 * 255).clip(0, 255).astype(np.uint8)
    return cv2.applyColorMap(normalized, _RED_GREEN_LUT)


def split_rgn_channels(bgr_image: np.ndarray) -> tuple:
    """Naive, UNCALIBRATED split of a MAPIR RGN-filter image into red/NIR bands.

    Single-sensor RGN cameras (e.g. MAPIR Survey3 RGN) don't need align_nir_to_red()
    -- one shutter press, one optical path, so red and NIR are already pixel-aligned
    within the same file. But per MAPIR's own documentation, the raw channels are
    NOT a clean split: the red channel is actually Red+NIR contaminated, the green
    channel is Green+NIR contaminated, and only the blue-position channel is pure
    NIR. Properly separating true red/NIR requires per-camera sensor-response
    calibration (MAPIR's calibration target + MCC software, or equivalent
    coefficients) that isn't available in this codebase. This function does the
    naive split anyway (red channel as-is, blue-position channel as NIR) so the
    rest of the pipeline (compute_ndvi/ndvi_to_heatmap) can be exercised end to
    end, but the result is NOT scientifically valid NDVI -- see the runtime
    warning in main().
    """
    red = bgr_image[:, :, 2]
    nir = bgr_image[:, :, 0]
    return red, nir


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="mode", required=True)

    dual_parser = subparsers.add_parser(
        "dual", help="Two separate camera bodies (e.g. a DIY NoIR + bandpass filter rig)"
    )
    dual_parser.add_argument("red_image", help="Path to the red-band (visible) image")
    dual_parser.add_argument("nir_image", help="Path to the NIR-band image")
    dual_parser.add_argument("output", help="Path to write the NDVI heatmap PNG")

    rgn_parser = subparsers.add_parser(
        "rgn", help="Single-sensor RGN camera (e.g. MAPIR Survey3 RGN) -- see split_rgn_channels() caveats"
    )
    rgn_parser.add_argument("rgn_image", help="Path to the single RGN-filter image")
    rgn_parser.add_argument("output", help="Path to write the NDVI heatmap PNG")

    args = parser.parse_args()

    if args.mode == "dual":
        red = cv2.imread(args.red_image, cv2.IMREAD_GRAYSCALE)
        nir = cv2.imread(args.nir_image, cv2.IMREAD_GRAYSCALE)
        if red is None or nir is None:
            raise SystemExit("Could not read one of the input images")
        nir, aligned_ok = align_nir_to_red(red, nir)
        if not aligned_ok:
            print("Continuing with the unaligned fallback -- see warning above.")
    else:
        bgr_image = cv2.imread(args.rgn_image, cv2.IMREAD_COLOR)
        if bgr_image is None:
            raise SystemExit("Could not read the RGN input image")
        print(
            "WARNING: naive/uncalibrated channel split -- MAPIR's raw RGN channels "
            "are contaminated (red channel is Red+NIR, not pure red). This is NOT "
            "scientifically valid NDVI until proper sensor-response calibration is "
            "applied (MAPIR calibration target + MCC software). Useful for "
            "exercising the pipeline shape only."
        )
        red, nir = split_rgn_channels(bgr_image)

    ndvi = compute_ndvi(red, nir)
    heatmap = ndvi_to_heatmap(ndvi)

    cv2.imwrite(args.output, heatmap)
    print(f"Mean NDVI: {ndvi.mean():.3f}")
    print(f"Wrote heatmap to {args.output}")


if __name__ == "__main__":
    main()
