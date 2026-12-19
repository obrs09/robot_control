import yaml
from .detector_config import STAGE, THRESHOLDS

ROOT = STAGE.parent
EXPERIMENT = {**yaml.safe_load((STAGE/'config/experiment.yaml').read_text()), **THRESHOLDS}
CAMERA = yaml.safe_load((ROOT/'stage_07a_base_camera/config/base_camera.yaml').read_text())['camera']
