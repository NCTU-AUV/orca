"""rfdetr_trt.decode 的結果要跟 rfdetr 的後處理一樣（所有 query × 類別取分數最高的 300 個，再過門檻）。

不需要 GPU、TensorRT、ROS，只要 numpy、OpenCV。
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from orca_perception.rfdetr_trt import NUM_SELECT, decode  # noqa: E402


def formula(boxes, logits, width, height, threshold, num_classes):
    """照 rfdetr 的順序直接寫：先排序取前 300，再過門檻、丟掉「沒有物體」。"""
    scores = 1.0 / (1.0 + np.exp(-logits))           # float32，跟 rfdetr 一樣：很高的分數會變成同分，照索引排
    rows = [(float(v), q, c) for q, r in enumerate(scores) for c, v in enumerate(r)]
    rows.sort(key=lambda r: (-r[0], r[1], r[2]))
    out = []
    for score, q, c in rows[:NUM_SELECT]:
        if score > threshold and c < num_classes:
            cx, cy, w, h = (float(v) for v in boxes[q])
            box = [(cx - w / 2) * width, (cy - h / 2) * height, (cx + w / 2) * width, (cy + h / 2) * height]
            out.append((c, score, np.clip(box, 0, [width, height, width, height])))
    return out


@pytest.mark.parametrize('dtype', [np.float16, np.float32])
@pytest.mark.parametrize('mean', [-9.0, -4.0, 0.0, 4.0])        # 0、4：過門檻的超過 300 個
def test_same_as_formula(mean, dtype):
    rng = np.random.default_rng(int(mean) + 20)
    boxes = rng.uniform(0, 1, (300, 4)).astype(dtype)
    logits = rng.normal(mean, 3, (300, 9)).astype(np.float32)
    det = decode(boxes, logits, 640, 480, 0.4, 8)
    want = formula(boxes, logits, 640, 480, 0.4, 8)
    assert len(want) > 0 and len(det.class_id) == len(want)
    assert [int(c) for c in det.class_id] == [c for c, _, _ in want]
    assert np.allclose(det.confidence, [s for _, s, _ in want], atol=1e-6)
    assert np.allclose(det.xyxy, [b for _, _, b in want], atol=1e-3)


def test_nothing_above_threshold():
    det = decode(np.zeros((300, 4), np.float32), np.full((300, 9), -9.0, np.float32), 640, 480, 0.4, 8)
    assert det.xyxy.shape == (0, 4) and len(det.class_id) == len(det.confidence) == 0


def test_boxes_outside_the_image():
    """桶子模型 clip=False：框不切，中心就是圓心，可以在畫面外。"""
    boxes, logits = np.full((300, 4), 0.5, np.float32), np.full((300, 4), -9.0, np.float32)
    boxes[0], logits[0, 0] = (1.1, -0.1, 1.0, 1.25), 3.0
    (x1, y1, x2, y2), = decode(boxes, logits, 640, 480, 0.4, 3, clip=False).xyxy
    assert ((x1 + x2) / 2, (y1 + y2) / 2) == pytest.approx((704, -48), abs=0.01)
    assert (x2 - x1, y2 - y1) == pytest.approx((640, 600), abs=0.01)
    assert decode(boxes, logits, 640, 480, 0.4, 3).xyxy[0].tolist() == pytest.approx([384, 0, 640, 252], abs=0.01)


def test_result_does_not_share_the_model_buffers():
    """畫框在另一條執行緒做，那時模型的輸出緩衝區已經被下一張圖蓋掉。"""
    boxes, logits = np.full((300, 4), 0.5, np.float32), np.full((300, 9), 3.0, np.float32)
    det = decode(boxes, logits, 640, 480, 0.4, 8)
    before = [a.copy() for a in (det.xyxy, det.class_id, det.confidence)]
    boxes[:], logits[:] = 0, -9
    assert all((a == b).all() for a, b in zip(before, (det.xyxy, det.class_id, det.confidence)))
