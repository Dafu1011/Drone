"""Scene target search with a wall-time budget; legacy step-based main.py stays separate."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'map-sidecar'))
from coverage_mission.search_cli import main

if __name__=='__main__':main(default_mode='fly',default_budget=600,default_start='dataset')
