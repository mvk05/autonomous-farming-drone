#!/usr/bin/env python3
"""
process_survey.py — runs on Jetson after data transfer from Pi
Processes georeferenced images, detects crop stress, builds health map
"""
import json
import os
import sys
import cv2
import numpy as np
from datetime import datetime

SURVEYS_DIR = os.path.expanduser("~/drone_data/surveys")
OUTPUT_DIR = os.path.expanduser("~/drone_data/health_maps")
os.makedirs(OUTPUT_DIR, exist_ok=True)

EARTH_RADIUS_M = 6378137.0
HEALTH_CELL_SIZE_M = 2.0
MIN_DETECTIONS_TO_FLAG = 2
MIN_SEVERITY_TO_FLAG = 0.3

def log(msg):
    print(f"[process_survey] {msg}")

def detect_crop_stress(image_path):
    """Detect stressed crops using HSV color analysis.
    Returns severity score 0.0-1.0 (0=healthy, 1=severe stress)"""
    img = cv2.imread(image_path)
    if img is None:
        return 0.0
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # Yellow stress detection (nitrogen deficiency, drought)
    yellow_lower = np.array([20, 60, 60])
    yellow_upper = np.array([35, 255, 255])
    yellow_mask = cv2.inRange(hsv, yellow_lower, yellow_upper)
    # Brown stress detection (disease, root problems)
    brown_lower = np.array([10, 60, 20])
    brown_upper = np.array([20, 255, 150])
    brown_mask = cv2.inRange(hsv, brown_lower, brown_upper)
    total_pixels = img.shape[0] * img.shape[1]
    stressed_pixels = cv2.countNonZero(yellow_mask) + cv2.countNonZero(brown_mask)
    severity = min(stressed_pixels / (total_pixels * 0.3), 1.0)
    return severity

def latlon_to_local_m(origin_lat, origin_lon, lat, lon):
    import math
    lat_rad = math.radians(origin_lat)
    north_m = math.radians(lat - origin_lat) * EARTH_RADIUS_M
    east_m = math.radians(lon - origin_lon) * EARTH_RADIUS_M * math.cos(lat_rad)
    return north_m, east_m

def cell_key(north_m, east_m):
    import math
    return (math.floor(north_m / HEALTH_CELL_SIZE_M), math.floor(east_m / HEALTH_CELL_SIZE_M))

def process_survey(survey_dir):
    log(f"Processing survey: {survey_dir}")
    json_files = sorted([f for f in os.listdir(survey_dir) if f.endswith('.json')])
    if not json_files:
        log("No metadata files found.")
        return
    log(f"Found {len(json_files)} frames to process")
    origin = None
    cells = {}
    detections = []
    for jf in json_files:
        meta_path = os.path.join(survey_dir, jf)
        img_path = meta_path.replace('.json', '.jpg')
        if not os.path.exists(img_path):
            continue
        with open(meta_path) as f:
            meta = json.load(f)
        lat = meta['latitude']
        lon = meta['longitude']
        alt = meta['altitude_m']
        if origin is None:
            origin = (lat, lon)
        severity = detect_crop_stress(img_path)
        log(f"Frame {meta['frame_index']}: lat={lat:.6f} lon={lon:.6f} severity={severity:.2f}")
        if severity > 0.1:
            north_m, east_m = latlon_to_local_m(origin[0], origin[1], lat, lon)
            key = cell_key(north_m, east_m)
            cell = cells.setdefault(key, {"count": 0, "max_severity": 0.0, "total_severity": 0.0, "lat": lat, "lon": lon})
            cell["count"] += 1
            cell["max_severity"] = max(cell["max_severity"], severity)
            cell["total_severity"] += severity
    # Find flagged zones
    flagged = []
    for (cx, cy), stats in cells.items():
        avg = stats["total_severity"] / stats["count"]
        if stats["count"] >= MIN_DETECTIONS_TO_FLAG and avg >= MIN_SEVERITY_TO_FLAG:
            flagged.append({
                "lat": stats["lat"],
                "lon": stats["lon"],
                "count": stats["count"],
                "avg_severity": avg,
                "max_severity": stats["max_severity"]
            })
    health_map = {
        "survey_dir": survey_dir,
        "processed_at": datetime.utcnow().isoformat(),
        "total_frames": len(json_files),
        "origin": {"lat": origin[0], "lon": origin[1]} if origin else None,
        "flagged_zones": flagged,
        "cell_size_m": HEALTH_CELL_SIZE_M
    }
    timestamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S")
    output_path = os.path.join(OUTPUT_DIR, f"health_map_{timestamp}.json")
    with open(output_path, 'w') as f:
        json.dump(health_map, f, indent=2)
    log(f"Health map saved: {output_path}")
    log(f"Found {len(flagged)} flagged zones")
    for zone in flagged:
        log(f"  FLAGGED: lat={zone['lat']:.6f} lon={zone['lon']:.6f} severity={zone['avg_severity']:.2f} ({zone['count']} detections)")
    return output_path

def main():
    surveys = sorted([
        os.path.join(SURVEYS_DIR, d)
        for d in os.listdir(SURVEYS_DIR)
        if os.path.isdir(os.path.join(SURVEYS_DIR, d))
    ])
    if not surveys:
        log(f"No surveys found in {SURVEYS_DIR}")
        return
    latest = surveys[-1]
    log(f"Processing most recent survey: {latest}")
    process_survey(latest)

if __name__ == '__main__':
    main()
