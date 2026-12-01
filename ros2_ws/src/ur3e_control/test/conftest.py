import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[2]
for pkg in ('ur3e_control', 'ur3e_geometry'):
    sys.path.insert(0, str(SRC / pkg))   # pure core modules, no installation needed
