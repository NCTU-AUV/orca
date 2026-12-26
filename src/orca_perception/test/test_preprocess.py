"""rfdetr_trt.preprocess 的結果要跟 rfdetr 的前處理公式一樣（縮放 → [0,1] → ImageNet 正規化）。

不需要 GPU、TensorRT、ROS，只要 numpy、OpenCV。

    cd src/orca_perception && python3 -m pytest test
"""
import glob
import os
import sys

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from orca_perception.rfdetr_trt import MEAN, STD, preprocess  # noqa: E402

REFERENCE = sorted(glob.glob(os.path.join(HERE, '../../../docs/sim/reference/*.[jp][pn]g')))


def formula(rgb, height, width):
    """照公式直接寫的版本：對 H×W×3 的陣列用廣播正規化。"""
    x = cv2.resize(rgb.astype(np.float32) * (1.0 / 255.0), (width, height), interpolation=cv2.INTER_LINEAR)
    x = (x - MEAN) / STD
    return np.ascontiguousarray(x.transpose(2, 0, 1)[None])


def check(rgb, height, width):
    out = preprocess(rgb, height, width)
    assert out.shape == (1, 3, height, width) and out.dtype == np.float32 and out.flags['C_CONTIGUOUS']
    assert np.abs(out - formula(rgb, height, width)).max() < 1e-5


@pytest.mark.parametrize('size', [(480, 640), (704, 704), (720, 1280), (97, 131)])
def test_random_image(size):
    """放大、縮小、不縮放。height、width 不同，弄反會被抓到。"""
    rgb = np.random.default_rng(0).integers(0, 256, (*size, 3), np.uint8)
    check(rgb, 704, 704)
    check(rgb, 320, 512)


def test_black_and_white():
    for value in (0, 255):
        check(np.full((480, 640, 3), value, np.uint8), 704, 704)


def test_writes_into_the_given_buffer():
    """偵測節點給模型的輸入緩衝區，直接寫進去。每次都要整個蓋掉，不能留下上一張的。"""
    out = np.full((1, 3, 704, 704), np.nan, np.float32)
    rng = np.random.default_rng(1)
    for _ in range(2):
        rgb = rng.integers(0, 256, (480, 640, 3), np.uint8)
        assert preprocess(rgb, 704, 704, out) is out
        assert (out == preprocess(rgb, 704, 704)).all()


@pytest.mark.parametrize('path', REFERENCE, ids=os.path.basename)
def test_reference_image(path):
    check(cv2.cvtColor(cv2.imread(path), cv2.COLOR_BGR2RGB), 704, 704)
