"""
SpacecraftNGC — 6U CubeSat Attitude Control Educational Simulator
=================================================================

Entry point.  Run this file to launch the GUI application.

  python main.py

Requirements: numpy, scipy, matplotlib  (see requirements.txt)
"""

import sys
import os

# Ensure the project root is on the path
sys.path.insert(0, os.path.dirname(__file__))

from spacecraft_ngc.gui.app import launch

if __name__ == '__main__':
    launch()
