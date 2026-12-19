"""Inference configuration shared by the real camera and ROS."""
from pathlib import Path
import json

STAGE = Path(__file__).resolve().parents[1]
THRESHOLDS = json.loads((STAGE / "config/detector.json").read_text())
