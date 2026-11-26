import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))   # for test/synthetic.py
sys.path.insert(0, str(Path(__file__).parents[1]))  # package without installation
