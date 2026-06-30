"""pytest bootstrap: put the project root on sys.path so `import aeronusa`
resolves when running `pytest` from anywhere in the repo."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
