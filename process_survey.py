#!/usr/bin/env python3
"""
process_survey.py — runs on Jetson after data transfer from Pi
Processes georeferenced images, detects crop stress, builds health map.

Reuses the same detection and aggregation logic as the live ROS pipeline
(drone_control.vision_detector.detect_stress, drone_control.health_mapper.
FieldHealthMap) instead of a separate reimplementation, so a batch-processed
survey and a live flight agree on what counts as "stressed" and "flagged."

Previously this script reimplemented both pieces independently (a
whole-frame HSV yellow/brown mask here vs. vision_detector's per-region
detector, and a hand-rolled cell dict here vs. FieldHealthMap there), with
different MIN_SEVERITY_TO_FLAG thresholds (0.3 vs 0.5) and a different
custom output JSON shape written to a different path
(~/drone_data/health_maps/health_map_<timestamp>.json) than the one
mission_replanner.py actually reads (health_mapper.FIELD_MAP_PATH, in
FieldHealthMap's to_json() shape) -- so a batch-processed survey's output
was never actually picked up by the replan step at all. This version writes
FIELD_MAP_PATH directly, in the same format health_mapper.py's live ROS
node writes, so mission_replanner.py works the same way after either path.
A timestamped archival copy is still kept under OUTPUT_DIR for provenance
of which survey batch produced which map.
"""

# Defers annotation evaluation -- not currently load-bearing (this script
# runs on a Jetson Orin Nano on JetPack 7.x / Ubuntu 24.04 / Python 3.12,
# which natively supports the `X | Y` union syntax below -- see
# HARDWARE.md), kept as cheap, harmless insurance against ever running this
# under an older Python where it wouldn't be.
from __future__ import annotations

import os

import cv2

from drone_control.health_mapper import FieldHealthMap, FIELD_MAP_PATH
from drone_control.vision_detector import detect_stress

import json
from datetime import datetime, timezone

SURVEYS_DIR = os.path.expanduser("~/drone_data/surveys")
OUTPUT_DIR = os.path.expanduser("~/drone_data/health_maps")  # archival copies only
os.makedirs(OUTPUT_DIR, exist_ok=True)
os.makedirs(os.path.dirname(FIELD_MAP_PATH), exist_ok=True)


def log(msg):
    print(f"[process_survey] {msg}")


def process_survey(survey_dir: str) -> str | None:
    log(f"Processing survey: {survey_dir}")
    json_files = sorted(f for f in os.listdir(survey_dir) if f.endswith('.json'))
    if not json_files:
        log("No metadata files found.")
        return None
    log(f"Found {len(json_files)} frames to process")

    field_map = FieldHealthMap()
    total_regions = 0

    for jf in json_files:
        meta_path = os.path.join(survey_dir, jf)
        img_path = meta_path.replace('.json', '.jpg')
        if not os.path.exists(img_path):
            continue

        with open(meta_path) as f:
            meta = json.load(f)
        lat, lon = meta['latitude'], meta['longitude']

        frame = cv2.imread(img_path)
        if frame is None:
            log(f"Frame {meta.get('frame_index', '?')}: could not read {img_path}, skipping.")
            continue

        regions = detect_stress(frame)
        log(f"Frame {meta.get('frame_index', '?')}: lat={lat:.6f} lon={lon:.6f} "
            f"-- {len(regions)} stressed region(s)")

        for region in regions:
            field_map.add_detection({**region, "position": {"lat": lat, "lon": lon}})
            total_regions += 1

    flagged = field_map.flagged_cells()
    payload = field_map.to_json()

    # Canonical path mission_replanner.py actually reads.
    with open(FIELD_MAP_PATH, 'w') as f:
        f.write(payload)
    log(f"Health map written to {FIELD_MAP_PATH} (read by mission_replanner.py)")

    # Timestamped archival copy, for provenance of which survey produced it.
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    archive_path = os.path.join(OUTPUT_DIR, f"health_map_{timestamp}.json")
    with open(archive_path, 'w') as f:
        json.dump({
            "survey_dir": survey_dir,
            "processed_at": datetime.now(timezone.utc).isoformat(),
            "total_frames": len(json_files),
            "total_stressed_regions": total_regions,
            "field_map": json.loads(payload),
        }, f, indent=2)
    log(f"Archival copy saved: {archive_path}")

    log(f"Found {len(flagged)} flagged zone(s)")
    for zone in flagged:
        log(f"  FLAGGED: lat={zone['lat']:.6f} lon={zone['lon']:.6f} "
            f"severity={zone['avg_severity']:.2f} ({zone['count']} detections)")

    return FIELD_MAP_PATH


def main():
    surveys = sorted(
        os.path.join(SURVEYS_DIR, d)
        for d in os.listdir(SURVEYS_DIR)
        if os.path.isdir(os.path.join(SURVEYS_DIR, d))
    )
    if not surveys:
        log(f"No surveys found in {SURVEYS_DIR}")
        return
    latest = surveys[-1]
    log(f"Processing most recent survey: {latest}")
    process_survey(latest)


if __name__ == '__main__':
    main()
