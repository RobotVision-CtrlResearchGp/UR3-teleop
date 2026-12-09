#!/usr/bin/env python3
"""Print shared default CLI tokens, one per line; never opens a device."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from teleop_v2.launch_parameters import parameter_arguments

if __name__ == "__main__":
    print("\n".join(parameter_arguments({})))
