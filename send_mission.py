#!/usr/bin/env python3
"""Sends latest health map from Jetson to Pi for mission replanning"""
import os
import subprocess
import glob

PI_IP = "10.0.0.110"
PI_USER = "mvk05"
HEALTH_MAPS_DIR = os.path.expanduser("~/drone_data/health_maps")

def log(msg):
    print(f"[send_mission] {msg}")

maps = sorted(glob.glob(f"{HEALTH_MAPS_DIR}/*.json"))
if not maps:
    log("No health maps to send.")
else:
    latest = maps[-1]
    log(f"Sending {latest} to Pi...")
    subprocess.run(["ssh", f"{PI_USER}@{PI_IP}", "mkdir -p ~/health_maps"])
    result = subprocess.run(["scp", latest, f"{PI_USER}@{PI_IP}:~/health_maps/"])
    if result.returncode == 0:
        log("Health map sent to Pi successfully.")
    else:
        log("Failed to send health map.")
