from pathlib import Path
import yaml

STAGE = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((STAGE/'config/rgbd.yaml').read_text())
OPTICAL = 'base_camera_optical_frame'
MAP = 'orbit_map'
