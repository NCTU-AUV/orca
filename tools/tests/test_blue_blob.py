"""底部相機的藍色塊和藍色比例（tools/cv/drum_cv.py 的 detect_blue_blob、blue_fill）：畫合成圖測，不用 ROS。"""
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'cv'))
from drum_cv import FILL_OF_BLOB, FILL_SIZES, blue_fill, detect_blue_blob  # noqa: E402

# BGR
FLOOR, MAT, BLUE, SHADE = (205, 185, 120), (70, 140, 40), (190, 70, 25), (60, 25, 10)


def scene(drum=(320, 240), axes=(50, 50), mat=(0, 90, 640, 390), color=BLUE, seed=0):
    img = np.full((480, 640, 3), FLOOR, np.uint8)
    if mat:
        cv2.rectangle(img, mat[:2], mat[2:], MAT, -1)
    if drum:
        cv2.ellipse(img, drum, axes, 0, 0, 360, color, -1)
    noise = np.random.default_rng(seed).normal(0, 6, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


def center(b):
    x1, y1, x2, y2 = b.bbox
    return (x1 + x2) / 2, (y1 + y2) / 2


@pytest.mark.parametrize('drum, axes', [((320, 240), (50, 50)), ((200, 260), (46, 46)), ((420, 220), (60, 48))])
def test_center_and_size(drum, axes):
    b = detect_blue_blob(scene(drum, axes))
    assert b is not None
    assert center(b) == pytest.approx(drum, abs=3)
    assert b.bbox[2] - b.bbox[0] == pytest.approx(2 * axes[0], abs=6)


def test_shadow_and_ball_inside_do_not_move_center():
    img = scene()
    cv2.circle(img, (325, 236), 32, SHADE, -1)          # 桶內陰影
    cv2.circle(img, (300, 250), 8, (255, 255, 255), -1)
    b = detect_blue_blob(img)
    assert b is not None and center(b) == pytest.approx((320, 240), abs=3)


def why(img):
    out = []
    assert detect_blue_blob(img, reject=out) is None, out
    return ' '.join(out)


def test_rejects():
    assert '太小' in why(scene(axes=(16, 16)))
    assert '綠墊' in why(scene(mat=None))                 # 藍色圓形，但不在綠墊上
    lane = scene(drum=None)
    cv2.rectangle(lane, (150, 200), (500, 250), BLUE, -1)      # 泳道線的一段
    assert '寬高比' in why(lane)
    box = scene(drum=None)
    cv2.rectangle(box, (270, 190), (370, 290), BLUE, -1)
    assert '橢圓度' in why(box)
    assert detect_blue_blob(scene(drum=None)) is None


def test_whole_floor_blue_is_not_a_drum():
    assert detect_blue_blob(np.full((480, 640, 3), BLUE, np.uint8)) is None


def test_bigger_junk_does_not_hide_the_drum():
    img = scene(drum=(450, 240))
    cv2.rectangle(img, (0, 0), (300, 80), BLUE, -1)            # 更大的藍色，碰到邊緣
    b = detect_blue_blob(img)
    assert b is not None and center(b) == pytest.approx((450, 240), abs=3)


@pytest.mark.parametrize('drum, side', [((15, 240), -1), ((625, 240), 1)])
def test_clipped_drum_is_reported_for_steering(drum, side):
    """被畫面邊緣切到：給方向（往哪邊移），分數較低，而且圓圈裡沒有藍色，不會放球。"""
    img = scene(drum)
    b = detect_blue_blob(img)
    assert b is not None and b.clipped and (center(b)[0] - 320) * side > 250
    assert b.score < detect_blue_blob(scene()).score
    assert max(f for f, _ in blue_fill(img, blob=b)) < 0.05


def fill(img, aim=(0.0, 0.0)):
    """任務端會用的那個圓圈：直徑是藍色塊 FILL_OF_BLOB 倍的。"""
    b = detect_blue_blob(img)
    fills = blue_fill(img, None, aim, b)
    assert len(fills) == len(FILL_SIZES) + 1
    want = FILL_OF_BLOB * min(b.bbox[2] - b.bbox[0], b.bbox[3] - b.bbox[1])
    return min(fills, key=lambda f: abs((f[1][2] - f[1][0]) - want))[0]


@pytest.mark.parametrize('off, lo, hi', [(0.0, 0.99, 1.0), (0.12, 0.98, 1.0), (0.25, 0.78, 0.90),
                                         (0.40, 0.48, 0.64), (0.95, 0.0, 0.02)])
def test_fill_vs_offset(off, lo, hi):
    """偏幾個直徑 → 藍色比例。直徑 60 cm：0.12 = 7 cm、0.25 = 15 cm、0.40 = 24 cm。"""
    assert lo <= fill(scene((320 + round(100 * off), 240))) <= hi


def test_fill_is_centred_on_aim():
    """電磁鐵在相機後方：aim_y = 0.25（往下 60 px）。桶子在 aim 才算對準，在畫面中央不算。"""
    assert fill(scene((320, 300)), (0.0, 0.25)) > 0.99
    assert fill(scene((320, 240)), (0.0, 0.25)) < 0.4


# 70° 鏡頭裝在平面窗後面、在水中：桶子直徑（px）。離桶口 1.4、1.2、1.0、0.85 m
@pytest.mark.parametrize('d', [266, 312, 379, 460])
def test_narrow_lens_underwater(d):
    """桶子佔畫面高的一半以上：照樣認得、置中時比例 100%。"""
    img = scene(axes=(d // 2, d // 2), mat=(0, 0, 640, 480))
    b = detect_blue_blob(img)
    assert b is not None and not b.clipped and center(b) == pytest.approx((320, 240), abs=3)
    assert fill(img) > 0.99


@pytest.mark.parametrize('off', [100, 200, 280, 340])
def test_narrow_lens_clipped_drum_still_gives_direction(off):
    """桶子偏到畫面下緣外（19～65 cm）：看得到一條就給方向，比例不夠、不放球。"""
    img = scene((320, 240 + off), (156, 156), (0, 0, 640, 480))
    b = detect_blue_blob(img)
    assert b is not None and b.clipped and center(b)[1] > 290
    assert fill(img) < 0.8


@pytest.mark.parametrize('part', [0.2, 0.3, 0.45, 0.6, 0.8])
@pytest.mark.parametrize('side', ['left', 'right', 'top', 'bottom'])
def test_blue_floor_beside_mat_is_not_a_drum(part, side):
    """池底被當成藍色、旁邊是綠墊（船在綠墊邊上）：只有一側是綠的，不管多大都不算。"""
    img = scene(drum=None, mat=(0, 0, 640, 480))
    w, h = int(640 * part), int(480 * part)
    img[{'left': np.s_[:, :w], 'right': np.s_[:, -w:], 'top': np.s_[:h], 'bottom': np.s_[-h:]}[side]] = BLUE
    assert detect_blue_blob(img) is None


@pytest.mark.parametrize('part', [0.5, 0.7])
def test_blue_floor_at_mat_corner_never_drops(part):
    """綠墊的角落：兩側是綠的，但不是相對的兩側。可以拿來決定方向，比例一律 0，不放球。"""
    img = scene(drum=None, mat=(0, 0, 640, 480))
    img[:int(480 * part), :int(640 * part)] = BLUE
    b = detect_blue_blob(img)
    assert b is None or not b.surrounded and max(f for f, _ in blue_fill(img, None, (0, 0), b)) == 0.0


def test_drum_taller_than_the_frame():
    """上下都被切掉，左右都是綠墊：還是桶子，中心、比例都能用。"""
    img = scene(axes=(265, 265), mat=(0, 0, 640, 480))
    b = detect_blue_blob(img)
    assert b is not None and b.clipped and b.surrounded and center(b) == pytest.approx((320, 240), abs=3)
    assert fill(img) > 0.99
