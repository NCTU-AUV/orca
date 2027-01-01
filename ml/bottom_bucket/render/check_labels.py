"""檢查標註：不看標註的算法，直接讓 Blender 拍。

  python check_labels.py [種類] [第一個 seed] [張數]

在每個標註過的桶口圓心放一個面向相機、半徑等於桶口的發光圓盤，另外沿著桶口放一圈發光的細線，其他東西全部拿掉再算圖。
圓盤在畫面裡就是標註的那個圓，拿它的位置、半徑跟標註比；細線要落在真正的桶口投影上。超出畫面的部分把畫布放大來拍。
"""
import math
import os
import sys

import bpy
import cv2
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene as S

BIG = 4                             # 畫布放大幾倍（焦距不變）：圓心在畫面外也拍得到


def shine(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    n = m.node_tree
    n.nodes.clear()
    e, o = n.nodes.new('ShaderNodeEmission'), n.nodes.new('ShaderNodeOutputMaterial')
    n.links.new(e.outputs[0], o.inputs[0])
    return m


def shot(cam, f, keep, level=127):
    """只拍 keep 這個物件，回傳放大畫布上的遮罩。"""
    s = bpy.context.scene
    for o in bpy.data.objects:
        o.hide_render = o is not keep and o is not cam
    s.world.node_tree.nodes['Background'].inputs[1].default_value = 0       # 天空也關掉，只剩這個物件會發光
    w, h = S.W * BIG, S.H * BIG
    s.render.engine, s.cycles.samples, s.cycles.use_denoising = 'CYCLES', 16, False
    s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = w, h, 100
    cam.data.lens = f * cam.data.sensor_width / w
    s.view_settings.view_transform = 'Raw'
    s.render.image_settings.file_format, s.render.filepath = 'PNG', os.path.join(bpy.app.tempdir, 'check.png')
    bpy.ops.render.render(write_still=True)
    return cv2.imread(s.render.filepath, 0) > level


def main(kind, seed, n):
    worst, done = [0., 0., 0.], 0
    while done < n:
        S.R, S.Q, S.FILL = np.random.default_rng([seed, S.KINDS[kind]]), np.random.default_rng([seed, S.KINDS[kind], 11]), (0., 0., 0.)
        bpy.ops.wm.read_factory_settings(use_empty=True)
        info = dict(seed=seed)
        b = S.build(kind, info)
        seed += 1
        if isinstance(b, str):
            continue
        cam, f, drums, _ = b
        bpy.context.view_layer.update()
        for o in bpy.data.objects:
            if o.name.startswith(('water', 'sunmask', 'hull')):
                o.hide_viewport = True
        bpy.context.view_layer.update()
        e = S.Eye(cam, f)
        grid = e.grid()
        for d in drums:
            lab, _ = S.label_drum(e, d, grid, info)
            x0, y0 = (S.W * (BIG - 1) / 2, S.H * (BIG - 1) / 2)     # 原本的畫面在放大畫布的正中間
            if not lab or not (lab['radius'] < lab['center'][0] + x0 < S.W * BIG - lab['radius'] and lab['radius'] < lab['center'][1] + y0 < S.H * BIG - lab['radius']):
                continue
            glow = shine('glow')
            t = np.arange(256) * 2 * math.pi / 256
            disc = S.obj('disc', [(d['a'] * math.cos(q), d['a'] * math.sin(q), 0) for q in t], [tuple(range(256))], glow)
            c = d['M'] @ Vector((0, 0, d['h']))
            disc.matrix_world = Matrix.Translation(c) @ cam.matrix_world.to_3x3().to_4x4()
            ring = S.tube('ring', [d['M'] @ Vector((d['a'] * math.cos(q), d['a'] * math.sin(q), d['h'])) for q in (*t, t[0])], .0003, glow, 6)
            m = shot(cam, f, disc)
            j, i = np.nonzero(m)
            centre = (i.mean() + .5 - x0, j.mean() + .5 - y0)
            r = math.sqrt(m.sum() / math.pi)
            dc, dr = math.dist(centre, lab['center']), abs(r - lab['radius'])
            m = shot(cam, f, ring, 8)
            j, i = np.nonzero(m)
            box = (i.min() - x0, j.min() - y0, i.max() + 1 - x0, j.max() + 1 - y0)
            db = max(abs(p - q) for p, q in zip(box, lab['rim_box'])) if lab['rim_box'] and i.min() > 0 and j.min() > 0 and i.max() < S.W * BIG - 1 and j.max() < S.H * BIG - 1 else 0.
            worst = [max(p, q) for p, q in zip(worst, (dc, dr, db))]
            done += 1
            print(f"RESULT {kind} {seed - 1} {lab['cls']} 圓心差 {dc:.2f} px 半徑差 {dr:.2f} px（半徑 {lab['radius']:.0f}）桶口外框差 {db:.2f} px", flush=True)
            for o in (disc, ring):
                bpy.data.objects.remove(o)
            if done == n:
                break
    print(f'RESULT 最大差距：圓心 {worst[0]:.2f} px、半徑 {worst[1]:.2f} px、桶口外框 {worst[2]:.2f} px')
    return max(worst[:2]) < 1 and worst[2] < 3


if __name__ == '__main__':
    a = sys.argv[1:]
    sys.exit(0 if main(a[0] if a else 's', int(a[1]) if len(a) > 1 else 1, int(a[2]) if len(a) > 2 else 8) else 1)
