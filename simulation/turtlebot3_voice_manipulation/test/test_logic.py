"""Tests that need no ROS: python3 -m pytest simulation/turtlebot3_voice_manipulation/test"""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))

from turtlebot3_voice_manipulation import arm_ik  # noqa: E402
from turtlebot3_voice_manipulation.mission import Mission, TIMEOUTS  # noqa: E402
from turtlebot3_voice_manipulation.parsing import parse  # noqa: E402
from turtlebot3_voice_manipulation.vision import find_cube, is_in_hand, pixel_to_floor  # noqa: E402


@pytest.mark.parametrize('sentence, colour', [
    ('Pick the red cube.', 'red'),
    ('please grab the GREEN block', 'green'),
    ('Va chercher le cube rouge', 'red'),
    ('Prends la boîte bleu', 'blue'),
    ('pick the fred cube', None),
    ('red cube please', None),
    ('pick the cube', None),
])
def test_parse(sentence, colour):
    assert parse(sentence) == colour


def test_arm_inverse_matches_forward():
    for x in np.arange(0.18, 0.255, 0.01):
        for y in (-0.05, 0.0, 0.05):
            plan = arm_ik.plan_pick(x, y, 0.03)
            assert plan is not None
            for q, height in zip(plan, (0.09, 0.03, 0.15)):
                assert arm_ik.forward(q)[:3] == pytest.approx((x, y, height), abs=1e-6)


def test_arm_out_of_reach():
    assert arm_ik.plan_pick(0.6, 0.0, 0.03) is None


K = np.array([[530.0, 0, 320], [0, 530.0, 240], [0, 0, 1]])
LOOKING_AHEAD = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])     # optical -> robot axes
CAMERA = np.array([0.08, 0.0, 0.10])


@pytest.mark.parametrize('x, y', [(0.4, 0.0), (1.0, 0.3), (1.0, -0.3)])
def test_cube_position_from_image(x, y):
    ray = LOOKING_AHEAD.T @ (np.array([x, y, 0.02]) - CAMERA)
    u, v = (K @ (ray / ray[2]))[:2]
    image = np.full((480, 640, 3), 120, np.uint8)
    image[int(v) - 10:int(v) + 11, int(u) - 10:int(u) + 11] = (20, 20, 200)      # red, in BGR
    bx, by, w, h = find_cube(image, 'red')
    assert find_cube(image, 'blue') is None
    found = pixel_to_floor(bx + w / 2, by + h / 2, K, LOOKING_AHEAD, CAMERA, 0.02)
    assert found == pytest.approx((x, y), abs=0.03)
    if y:
        assert math.copysign(1, found[1]) == math.copysign(1, y)     # left stays left


def test_pixel_above_horizon():
    assert pixel_to_floor(320, 100, K, LOOKING_AHEAD, CAMERA, 0.02) is None


def test_cube_in_hand():
    assert is_in_hand((250, 80, 130, 120), K, LOOKING_AHEAD, 0.04)            # lifted cube
    assert not is_in_hand((300, 130, 35, 35), K, LOOKING_AHEAD, 0.04)         # fingertip marker
    assert not is_in_hand((250, 300, 130, 120), K, LOOKING_AHEAD, 0.04)       # cube on the floor


def test_mission_success_then_ready_again():
    m = Mission()
    orders = [m.event(e, 1.0) for e in ('ready', 'command', 'found', 'nav_done', 'arm_done')]
    assert orders == [[], [('nav', 'search')], [('nav', 'go')], [('arm', 'grasp')], []]
    assert m.state == 'SUCCESS'
    m.tick(10.0)
    assert m.state == 'LISTENING'


def test_mission_ignores_late_events():
    m = Mission()
    m.event('ready', 0.0)
    m.event('command', 0.0)
    assert m.event('arm_done', 0.0) == [] and m.state == 'OBJECT_DETECTION'


def test_mission_times_out():
    m = Mission()
    m.event('ready', 0.0)
    m.event('command', 0.0)
    assert m.tick(TIMEOUTS['OBJECT_DETECTION'] + 1) == [('nav', 'stop')]
    assert m.state == 'FAILURE'
