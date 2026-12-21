#!/usr/bin/env python3
"""Aggregate GPS-tagged crop-stress detections into a 2D field health map.

Subscribes to vision_detector's /vision_detector/detections stream and buckets
detections into a local meter-grid (flat-earth approximation, same approach as
grid_mission.py -- fine at field scale), so repeat/nearby detections reinforce
each other rather than each producing a separate flagged point. The map is
republished live and periodically written to disk so mission_replanner can
consume it either as a running topic or as a file after the fact.
"""

import json
import math
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

EARTH_RADIUS_M = 6378137.0  # matches grid_mission.py's flat-earth approximation

HEALTH_CELL_SIZE_M = 2.0
MIN_DETECTIONS_TO_FLAG = 2   # ignore one-off noise from a single frame
MIN_SEVERITY_TO_FLAG = 0.5

FIELD_MAP_WRITE_INTERVAL_S = 5.0
FIELD_MAP_PATH = os.path.expanduser("~/drone_missions/health_map.json")


def latlon_to_local_m(origin_lat: float, origin_lon: float, lat: float, lon: float):
    """(lat, lon) -> (north_m, east_m) offset from origin. Inverse of
    grid_mission.local_to_global()."""
    lat_rad = math.radians(origin_lat)
    north_m = math.radians(lat - origin_lat) * EARTH_RADIUS_M
    east_m = math.radians(lon - origin_lon) * EARTH_RADIUS_M * math.cos(lat_rad)
    return north_m, east_m


def cell_key(north_m: float, east_m: float, cell_size_m: float = HEALTH_CELL_SIZE_M):
    return (math.floor(north_m / cell_size_m), math.floor(east_m / cell_size_m))


def cell_center_latlon(origin_lat: float, origin_lon: float, cell_x: int, cell_y: int,
                        cell_size_m: float = HEALTH_CELL_SIZE_M):
    north_m = (cell_x + 0.5) * cell_size_m
    east_m = (cell_y + 0.5) * cell_size_m
    lat_rad = math.radians(origin_lat)
    lat = origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = origin_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(lat_rad)))
    return lat, lon


class FieldHealthMap:
    """Pure aggregation logic, no ROS/MAVSDK dependency -- easy to unit test."""

    def __init__(self):
        self.origin = None  # (lat, lon) of the first detection received
        self.cells = {}      # (cell_x, cell_y) -> {"count", "max_severity", "total_severity"}

    def add_detection(self, detection: dict) -> None:
        """detection may optionally carry "low_confidence": True -- set by a
        source whose own alignment/registration step degraded for this
        reading (e.g. ndvi_pipeline.align_nir_to_red() falling back after
        ECC failed to converge, see detect_stress_ndvi()). Classical
        vision_detector.detect_stress() detections never set this (no
        multi-camera registration step to degrade), so it defaults to False
        and existing callers/tests are unaffected.
        """
        position = detection.get("position")
        if not position:
            return  # can't map a detection without a position fix

        lat, lon = position["lat"], position["lon"]
        if self.origin is None:
            self.origin = (lat, lon)

        north_m, east_m = latlon_to_local_m(self.origin[0], self.origin[1], lat, lon)
        key = cell_key(north_m, east_m)
        cell = self.cells.setdefault(
            key,
            {"count": 0, "max_severity": 0.0, "total_severity": 0.0, "low_confidence_count": 0},
        )
        severity = detection.get("severity", 0.0)
        cell["count"] += 1
        cell["max_severity"] = max(cell["max_severity"], severity)
        cell["total_severity"] += severity
        if detection.get("low_confidence"):
            cell["low_confidence_count"] += 1

    def flagged_cells(self, min_count: int = MIN_DETECTIONS_TO_FLAG,
                       min_severity: float = MIN_SEVERITY_TO_FLAG) -> list:
        """Cells worth a closer look: enough repeat detections, high enough severity."""
        results = []
        for (cell_x, cell_y), stats in self.cells.items():
            if stats["count"] < min_count:
                continue
            avg_severity = stats["total_severity"] / stats["count"]
            if avg_severity < min_severity:
                continue
            lat, lon = cell_center_latlon(self.origin[0], self.origin[1], cell_x, cell_y)
            low_confidence_count = stats.get("low_confidence_count", 0)
            results.append({
                "lat": lat,
                "lon": lon,
                "count": stats["count"],
                "avg_severity": avg_severity,
                "max_severity": stats["max_severity"],
                "low_confidence_count": low_confidence_count,
                # True when every detection backing this flag came from a
                # degraded-alignment reading -- worth a human looking at the
                # raw imagery before committing a replan flight to it.
                "all_low_confidence": low_confidence_count == stats["count"],
            })
        return results

    def to_json(self) -> str:
        return json.dumps({
            "origin": {"lat": self.origin[0], "lon": self.origin[1]} if self.origin else None,
            "cell_size_m": HEALTH_CELL_SIZE_M,
            "cells": [
                {"cell_x": cell_x, "cell_y": cell_y, **stats}
                for (cell_x, cell_y), stats in self.cells.items()
            ],
        })

    @staticmethod
    def _migrate_cell_stats(stats: dict) -> dict:
        """Add low_confidence_count=0 to cells serialized before that field
        existed, so from_json() can read an older health_map.json without error."""
        return {"low_confidence_count": 0, **stats}

    @classmethod
    def from_json(cls, payload: str) -> "FieldHealthMap":
        """Rehydrate a map written by to_json(), e.g. for mission_replanner to
        re-run the same flagging logic against a map saved by a prior run."""
        data = json.loads(payload)
        field_map = cls()
        if data["origin"] is not None:
            field_map.origin = (data["origin"]["lat"], data["origin"]["lon"])
        for cell in data["cells"]:
            key = (cell["cell_x"], cell["cell_y"])
            field_map.cells[key] = cls._migrate_cell_stats({
                "count": cell["count"],
                "max_severity": cell["max_severity"],
                "total_severity": cell["total_severity"],
                **({"low_confidence_count": cell["low_confidence_count"]}
                   if "low_confidence_count" in cell else {}),
            })
        return field_map


class HealthMapperNode(Node):
    def __init__(self):
        super().__init__('health_mapper')
        self.get_logger().info("Health mapper node started.")

        self.field_map = FieldHealthMap()
        self.publisher = self.create_publisher(String, '/health_mapper/field_map', 10)
        self.create_subscription(String, '/vision_detector/detections', self._on_detection, 10)
        self.create_timer(FIELD_MAP_WRITE_INTERVAL_S, self._publish_and_write)

        os.makedirs(os.path.dirname(FIELD_MAP_PATH), exist_ok=True)

    def _on_detection(self, msg: String) -> None:
        try:
            detection = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn("Could not parse detection message, skipping.")
            return
        self.field_map.add_detection(detection)

    def _publish_and_write(self) -> None:
        payload = self.field_map.to_json()

        msg = String()
        msg.data = payload
        self.publisher.publish(msg)

        with open(FIELD_MAP_PATH, 'w') as f:
            f.write(payload)


def main(args=None):
    rclpy.init(args=args)
    node = HealthMapperNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("Health mapper interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
