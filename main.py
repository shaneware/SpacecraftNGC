"""
SpacecraftNGC: GNC for a 6U Earth-imaging CubeSat, as an educational simulator.

  python main.py                 open the web GUI in your browser (http://127.0.0.1:8080)
  python main.py --port 9000     on another port
  python main.py --hosted        as a public demo (per-visitor limits, no C++ target)

Same as `python -m spacecraft_ngc.web`.  Requirements: requirements.txt.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from spacecraft_ngc.web.__main__ import main

if __name__ == '__main__':
    sys.exit(main())
