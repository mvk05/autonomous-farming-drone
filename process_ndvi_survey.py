#!/usr/bin/env python3
"""
process_ndvi_survey.py — batch-process a dual-camera (red + NIR) survey into
the same field health map process_survey.py writes, via NDVI instead of the
single-camera HSV detector.

DORMANT ON CURRENT HARDWARE: this vehicle's camera (a Waveshare/Arducam
IMX219 CSI module -- see HARDWARE.md at the repo root) is ordinary RGB, with
no NIR band -- it can't produce the red/NIR image pairs this script needs.
Kept for if a multispectral camera gets added later; process_survey.py
(single-camera HSV) is the pipeline that actually runs on this hardware
today.

Mirrors process_survey.py's shape (directory of per-frame metadata + images,
written to the same canonical FIELD_MAP_PATH FieldHealthMap uses, read by
mission_replanner.py) but for a dual-camera rig: each frame's metadata names
a red image and a NIR image instead of one frame, align_nir_to_red() +
compute_ndvi() replace detect_stress(), and detect_stress_ndvi()'s
low_confidence flag (set when ECC alignment fell back for that frame) is
carried into FieldHealthMap so a flagged zone built entirely from
degraded-alignment frames is visible as such in flagged_cells() output,
rather than silently treated the same as a clean reading.

Before this, nothing in this codebase connected ndvi_pipeline.py to
FieldHealthMap/mission_replanner.py at all -- it was a standalone CLI that
only ever wrote a single heatmap PNG for one image pair at a time.

Expected per-frame metadata shape (one .json per frame, matching the
red/NIR image pair by filename), same convention as process_survey.py:
    {"latitude": <float>, "longitude": <float>, "frame_index": <int>}
with <stem>_red.jpg and <stem>_nir.jpg alongside <stem>.json.
"""
import os
import json
from datetime import datetime, timezone

import cv2

from drone_control.health_mapper import FieldHealthMap, FIELD_MAP_PATH
from drone_control.ndvi_pipeline import align_nir_to_red, compute_ndvi, detect_stress_ndvi

SURVEYS_DIR = os.path.expanduser("~/drone_data/ndvi_surveys")
OUTPUT_DIR = os.path.expanduser("~/drone_data/health_maps")  # archival copies only, shared with process_survey.py
os.makedirs(OUTPUT_DIR, exist_ok=True)
os.makedirs(os.path.dirname(FIELD_MAP_PATH), exist_ok=True)


def log(msg):
    print(f"[process_ndvi_survey] {msg}")


def process_ndvi_survey(survey_dir: str):
    log(f"Processing NDVI survey: {survey_dir}")
    json_files = sorted(f for f in os.listdir(survey_dir) if f.endswith('.json'))
    if not json_files:
        log("No metadata files found.")
        return None
    log(f"Found {len(json_files)} frame pairs to process")

    field_map = FieldHealthMap()
    total_regions = 0
    low_confidence_frames = 0

    for jf in json_files:
        meta_path = os.path.join(survey_dir, jf)
        stem = meta_path[:-len('.json')]
        red_path = stem + '_red.jpg'
        nir_path = stem + '_nir.jpg'
        if not (os.path.exists(red_path) and os.path.exists(nir_path)):
            log(f"Missing red/NIR image for {jf}, skipping.")
            continue

        with open(meta_path) as f:
            meta = json.load(f)
        lat, lon = meta['latitude'], meta['longitude']

        red = cv2.imread(red_path, cv2.IMREAD_GRAYSCALE)
        nir = cv2.imread(nir_path, cv2.IMREAD_GRAYSCALE)
        if red is None or nir is None:
            log(f"Frame {meta.get('frame_index', '?')}: could not read images, skipping.")
            continue

        aligned_nir, aligned_ok = align_nir_to_red(red, nir)
        if not aligned_ok:
            low_confidence_frames += 1
        ndvi = compute_ndvi(red, aligned_nir)

        regions = detect_stress_ndvi(ndvi, aligned_ok)
        log(f"Frame {meta.get('frame_index', '?')}: lat={lat:.6f} lon={lon:.6f} "
            f"-- {len(regions)} stressed region(s), aligned_ok={aligned_ok}")

        for region in regions:
            field_map.add_detection({**region, "position": {"lat": lat, "lon": lon}})
            total_regions += 1

    flagged = field_map.flagged_cells()
    payload = field_map.to_json()

    with open(FIELD_MAP_PATH, 'w') as f:
        f.write(payload)
    log(f"Health map written to {FIELD_MAP_PATH} (read by mission_replanner.py)")

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    archive_path = os.path.join(OUTPUT_DIR, f"ndvi_health_map_{timestamp}.json")
    with open(archive_path, 'w') as f:
        json.dump({
            "survey_dir": survey_dir,
            "processed_at": datetime.now(timezone.utc).isoformat(),
            "total_frames": len(json_files),
            "total_stressed_regions": total_regions,
            "low_confidence_frames": low_confidence_frames,
            "field_map": json.loads(payload),
        }, f, indent=2)
    log(f"Archival copy saved: {archive_path}")

    log(f"Found {len(flagged)} flagged zone(s) ({low_confidence_frames} frame(s) had degraded alignment)")
    for zone in flagged:
        confidence_note = " [ALL LOW CONFIDENCE -- verify before replanning]" if zone["all_low_confidence"] else ""
        log(f"  FLAGGED: lat={zone['lat']:.6f} lon={zone['lon']:.6f} "
            f"severity={zone['avg_severity']:.2f} ({zone['count']} detections){confidence_note}")

    return FIELD_MAP_PATH


def main():
    surveys = sorted(
        os.path.join(SURVEYS_DIR, d)
        for d in os.listdir(SURVEYS_DIR)
        if os.path.isdir(os.path.join(SURVEYS_DIR, d))
    )
    if not surveys:
        log(f"No NDVI surveys found in {SURVEYS_DIR}")
        return
    latest = surveys[-1]
    log(f"Processing most recent NDVI survey: {latest}")
    process_ndvi_survey(latest)


if __name__ == '__main__':
    main()
