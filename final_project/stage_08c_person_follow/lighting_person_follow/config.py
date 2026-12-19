from pathlib import Path
import yaml

STAGE=Path(__file__).resolve().parents[1]
FOLLOW=yaml.safe_load((STAGE/'config/follow.yaml').read_text())
