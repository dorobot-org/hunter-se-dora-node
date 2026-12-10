#!/usr/bin/env python3
"""dora node entry (driver agilex_hunter_v2 node.path): the chassis adapter, agilex_hunter_node.chassis_node."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from agilex_hunter_node.chassis_node import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
