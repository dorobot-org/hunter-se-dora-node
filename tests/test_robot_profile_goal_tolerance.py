"""The Hunter SE's arrival settings in robots/agilex_hunter_se/robot.yaml (modules.pure_pursuit).

RPP declares SUCCEEDED, and stops, the moment the pose is within xy_goal_tolerance while the car still runs at the
approach floor (min_approach_linear_velocity). At 0.10 m the stop happened at the edge of the 0.10 m acceptance. In P5
real-car goal C (2026-12-09) the car stopped short at 10.1 cm, coasted 2.7 cm and was pulled back 4.1 cm by a
localization correction: 10.5 cm. A 1000-run closed-loop study (the real RppController, P5's rendered parameters, a
plant fitted to the P5 logs) gave 0.06 m: mean 5.9 -> 2.7 cm, > 10 cm 2.2% -> 0%, about +0.4 s per goal. A lower
min_approach_linear_velocity was worse: the car stops short, and the coast helps."""
from pathlib import Path

import yaml

ROBOT = Path(__file__).resolve().parents[1] / "robots" / "agilex_hunter_se" / "robot.yaml"


def _pure_pursuit():
    return yaml.safe_load(ROBOT.read_text())["modules"]["pure_pursuit"]


def test_xy_goal_tolerance_leaves_a_margin_inside_the_10_cm_acceptance():
    assert _pure_pursuit()["xy_goal_tolerance"] == 0.06


def test_approach_floor_and_yaw_tolerance_stay_as_tested():
    pp = _pure_pursuit()
    assert pp["min_approach_linear_velocity"] == 0.1
    assert pp["yaw_goal_tolerance"] == 0.20
