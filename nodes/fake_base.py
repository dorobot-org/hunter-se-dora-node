#!/usr/bin/env python3
"""conformance double entry (driver agilex_hunter_v2 double.program): agilex_hunter_node.double.fake_hunter_base."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from agilex_hunter_node.double.fake_hunter_base import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
