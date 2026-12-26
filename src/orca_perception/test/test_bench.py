"""bench 的節奏、統計（假模型，不需要 GPU）。"""
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from orca_perception import bench  # noqa: E402


class FakeModel:
    stages = (0.001, 0.010, 0.0005)
    calls = 0

    def predict(self, rgb, threshold):
        self.calls += 1
        time.sleep(0.010)


def test_measure_keeps_the_pace_and_skips_warmup():
    model, start = FakeModel(), time.perf_counter()
    rows, cpu = bench.measure(model, bench.load_images('/no/such/*'), 1.0, 20)
    assert rows.shape == (20, 3) and model.calls == 20 + bench.WARMUP
    assert 0.9 < time.perf_counter() - start < 3.0
    assert 0 <= cpu < 0.5                                   # 睡著等，不佔 CPU
    text = bench.line('x', rows, cpu)
    assert '前處理   1.0' in text and 'GPU  10.0' in text and '合計  11.5' in text


def test_reference_images_are_resized_to_the_camera_size():
    here = os.path.dirname(os.path.abspath(__file__))
    images = bench.load_images(os.path.join(here, '../../../docs/sim/reference/*.[jp][pn]g'))
    assert images and all(i.shape == (480, 640, 3) and i.dtype == np.uint8 for i in images)
