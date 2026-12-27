"""colour.py（量框裡那個東西的顏色）的測試，不需要 ROS。"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from orca_perception import colour

WATER, RED, BLUE = (20, 90, 160), (120, 60, 80), (15, 40, 150)


def linear(rgb):
    return [(v / 255) ** 2.2 for v in rgb]


def scene(pole=RED, x=100, width=6, noise=0, water=WATER):
    """水裡一根直的桿子（y 50～350）。"""
    img = np.zeros((480, 640, 3), np.int16) + np.array(water)
    img[50:350, x:x + width] = pole
    if noise:
        img += np.random.default_rng(1).integers(-noise, noise + 1, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


@pytest.mark.parametrize('box', [(98, 50, 108, 350), (90, 40, 112, 355), (100, 50, 106, 350)])
def test_thin_pole(box):
    """框比桿子寬很多、桿子不在框的正中間，量到的還是桿子，不是水。"""
    assert colour.measure(scene(noise=6), box, True) == pytest.approx(linear(RED), abs=0.02)


def test_pole_at_the_side_of_the_picture():
    """只剩一邊有水可以比；框超出畫面。"""
    assert colour.measure(scene(x=0), (-3, 50, 9, 350), True) == pytest.approx(linear(RED), abs=0.01)
    assert colour.measure(scene(x=634), (630, 50, 645, 350), True) == pytest.approx(linear(RED), abs=0.01)


def test_order_survives_blue_water():
    """水把紅色吸掉九成：數字變了，但紅的還是比藍的紅。"""
    red, blue = (colour.measure(scene([v * f for v, f in zip(c, (0.35, 0.8, 1.0))], water=(4, 50, 150)),
                                (97, 50, 109, 350), True) for c in (RED, BLUE))
    assert red[0] / red[2] > 3 * blue[0] / blue[2]


def test_drum_uses_the_middle():
    img = scene()
    img[200:300, 200:320] = BLUE
    assert colour.measure(img, (195, 190, 325, 310), False) == pytest.approx(linear(BLUE), abs=0.01)


def test_nothing_to_measure():
    """整個在畫面外、大小是 0、沒有兩旁的水：不能出錯。"""
    img = scene()
    assert colour.measure(img, (700, 50, 710, 350), True) is None
    assert colour.measure(img, (700, 500, 800, 600), False) is None
    assert colour.measure(img, (0, 0, 640, 480), True) is None
    for thin in (True, False):
        got = colour.measure(img, (102, 200, 102, 200), thin)
        assert got is None or len(got) == 3


def test_time_does_not_grow_with_the_box():
    """框很大也只看固定那麼多點。"""
    for size in (10, 59, 60, 61, 119, 120, 121, 480):
        seen = colour._part(scene(), (0, size), (0, size))
        assert 0 < seen.shape[0] <= colour.ROWS + 1 and 0 < seen.shape[1] <= colour.COLS + 1
