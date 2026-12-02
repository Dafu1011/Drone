"""Launch the multilayer exploration preview; this command does not fly."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'map-sidecar'))
from coverage_mission.prediction_server import main

if __name__ == '__main__':
    main()
