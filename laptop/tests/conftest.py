import os
import sys
from pathlib import Path

os.environ.setdefault("MPLBACKEND", "Agg")   # plots without opening windows
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
