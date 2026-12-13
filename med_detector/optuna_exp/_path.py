import sys
from pathlib import Path

MED_DETECTOR_DIR = Path(__file__).resolve().parent.parent
if str(MED_DETECTOR_DIR) not in sys.path:
    sys.path.insert(0, str(MED_DETECTOR_DIR))
