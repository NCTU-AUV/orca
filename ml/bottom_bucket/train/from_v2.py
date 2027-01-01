"""把船上現在用的 v2（RF-DETR Large，8 類，看過很多水下的桶子）改成 Small 可以接著訓練的起點。

  python from_v2.py <v2 的 checkpoint_best_total.pth> <輸出.pth>

兩者的骨幹一樣，只差：位置編碼（44×44 → 32×32，內插）、解碼器層數（4 → 3，丟掉最後一層）、類別（藍桶、紅桶沿用，球從頭學）。
"""
import sys

import torch
import torch.nn.functional as F

src, out = sys.argv[1:3]
m = dict(torch.load(src, map_location='cpu', weights_only=False)['model'])
k = 'backbone.0.encoder.encoder.embeddings.position_embeddings'
p = m[k]
g = p[:, 1:].reshape(1, 44, 44, -1).permute(0, 3, 1, 2)
m[k] = torch.cat([p[:, :1], F.interpolate(g, (32, 32), mode='bicubic', antialias=True).permute(0, 2, 3, 1).reshape(1, 1024, -1)], 1)
m = {n: v for n, v in m.items() if 'decoder.layers.3.' not in n}
for n in m:
    if 'class_embed' in n:
        m[n] = m[n][[7, 6, 8, 8]].clone()           # v2 的順序：…, 6 red_drum, 7 blue_drum, 8 背景
torch.save(dict(model=m, args=dict(class_names=['blue_drum', 'red_drum', 'ball'], num_classes=3, resolution=512, patch_size=16, positional_encoding_size=32)), out)
print('寫好', out, len(m))
