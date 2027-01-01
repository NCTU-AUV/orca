"""讓 RF-DETR 1.12.0 的框可以超出畫面。import 這個檔就生效，不用改套件本身。訓練、偵測、以後轉檔都要用。

套件有四個地方會把框切到畫面內：
  1. datasets/coco.py ConvertCoco      讀標註時 → 這裡換成沒切過的框
  2. models/postprocess.py             輸出時   → 這裡拿掉
  3. datasets/transforms.py（albumentations）  只要 aug_config 有東西，連縮放圖片都會走這條路、都會切
  4. datasets/kornia_transforms.py（GPU 擴增）
     → 3、4 都不用：訓練時給 aug_config={}，翻轉、亮度、顏色、模糊、雜訊在這裡讀圖時就做好

解碼器只在「框的範圍內」取樣看圖，框大半在畫面外時取樣點也大半落在外面。試過改成只在看得到的那一塊取樣：
同樣練 15 輪，190 張驗證圖找到的桶子反而從 74 % 變 67 %，所以不改。
"""
import random
from importlib.metadata import version

import cv2
import numpy as np
import torch
from PIL import Image
from rfdetr.datasets import coco
from rfdetr.models import postprocess
from rfdetr.utilities import box_ops

assert version('rfdetr') == '1.12.0', '這個外掛只對過 rfdetr 1.12.0，換版本要重新檢查上面四個地方'


def jitter(image):
    """只改顏色和清晰度，不動位置。"""
    u, x = random.uniform, np.asarray(image, np.float32)
    if random.random() < .5:                        # 亮度、對比
        x = (x - x.mean()) * u(.8, 1.2) + x.mean() + 255 * u(-.15, .15)
    if random.random() < .5:                        # 每個顏色各自的增益（白平衡不同）
        x = x * np.array([u(.88, 1.12) for _ in range(3)], np.float32)
    if random.random() < .35:                       # 飽和度：實拍的桶子常常比合成的鮮豔很多
        g = x @ np.array((.3, .59, .11), np.float32)
        x = g[..., None] + (x - g[..., None]) * u(.7, 2.)
    if random.random() < .12:                       # 白平衡差很多、有的顏色衝到頂
        x = x * np.array([u(.75, 1.4) for _ in range(3)], np.float32)
    if random.random() < .15:
        x = cv2.GaussianBlur(x, (0, 0), u(.5, 1.2))
    if random.random() < .15:
        x = x + np.random.default_rng(random.getrandbits(32)).normal(0, 255 * u(.01, .04), x.shape)
    return Image.fromarray(np.clip(x, 0, 255).astype(np.uint8))


class Convert(coco.ConvertCoco):
    """Mac、Windows 會另開新的程序讀圖，那裡不會執行 train.py；用自己的類別，新程序拆開資料時就一定會載入這個檔。"""

    def __call__(self, image, target):
        return convert(self, image, target)


def convert(self, image, target):
    anno = [o for o in target['annotations'] if not o.get('iscrowd')]
    image, out = _convert(self, image, target)
    w, h = image.size
    b = torch.as_tensor([o['bbox'] for o in anno], dtype=torch.float32).reshape(-1, 4)
    b[:, 2:] += b[:, :2]
    c = b.clone()
    c[:, 0::2].clamp_(0, w)
    c[:, 1::2].clamp_(0, h)
    b = b[(c[:, 2] > c[:, 0]) & (c[:, 3] > c[:, 1])]                # 原本的規則：完全在畫面外的不要
    assert len(b) == len(out['boxes'])
    train = getattr(self, 'train', False)
    self.flipped = lr, ud = [train and random.random() < .5 for _ in range(2)]
    if train:
        image = jitter(image)
    if lr:
        image, b = image.transpose(0), b[:, [2, 1, 0, 3]] * torch.tensor([-1., 1, -1, 1]) + torch.tensor([w, 0., w, 0])
    if ud:
        image, b = image.transpose(1), b[:, [0, 3, 2, 1]] * torch.tensor([1., -1, 1, -1]) + torch.tensor([0., h, 0, h])
    out['boxes'] = b
    return image, out


def scale(out_bbox, topk_boxes, target_sizes):
    b = torch.gather(box_ops.box_cxcywh_to_xyxy(out_bbox), 1, topk_boxes.unsqueeze(-1).expand(-1, -1, 4))
    h, w = target_sizes.unbind(1)
    return b * torch.stack([w, h, w, h], dim=1).to(b.dtype)[:, None, :]


def init(self, img_folder, *a, **k):
    _init(self, img_folder, *a, **k)
    self.prepare.__class__ = Convert
    self.prepare.train = 'train' in str(img_folder).replace('\\', '/').split('/')[-1]


_convert, _init = coco.ConvertCoco.__call__, coco.CocoDetection.__init__
coco.CocoDetection.__init__ = init
postprocess.PostProcess._gather_and_scale_boxes = staticmethod(scale)
