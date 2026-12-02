"""Independent coverage objective; does not import or alter target-search main.py."""
from pathlib import Path
import sys

sidecar=Path(__file__).resolve().parents[1]/'map-sidecar'
sys.path.insert(0,str(sidecar))
from coverage_mission.cli import main

if __name__=='__main__':main()
