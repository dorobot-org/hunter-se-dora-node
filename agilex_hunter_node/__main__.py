"""python -m agilex_hunter_node <config.json>: the chassis adapter node."""
import sys

from .chassis_node import main

sys.exit(main())
