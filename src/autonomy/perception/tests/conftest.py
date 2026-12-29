"""Make `perception` importable without setting PYTHONPATH.

The control tests are run with `PYTHONPATH=src/autonomy/control`. This file
adds the package directory itself, so the perception tests also run from the
repository root with no environment setup.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
