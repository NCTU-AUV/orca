#!/usr/bin/env python3
# /// script
# requires-python = ">=3.9,<3.13"
# dependencies = ["cadquery==2.*"]
# ///
"""底座（含 DVL）、車頂零件的 STEP → 模擬用的 STL。不需要 SolidWorks。

    uv run tools/cad/step_mesh.py <ORCA AUV 5.0 資料夾> sim/models/orca/meshes

讀 ORCA AUV 5.0 的「防傾斜零件」：底座_改裝後.STEP、車頂零件_裝車位置.STEP。兩個檔都在
「外殼重作版組合件.SLDASM」的座標上（mm，+Y 上、-Z 船頭），這裡換成模擬機體 FLU（m），
原點跟 sldasm_mesh.py 一樣是外殼加推進器的外框中心，所以 model.sdf 裡這幾個 visual 的 pose 都是 0。

    base_frame.stl  底座的鋁擠、角碼、DVL 固定條
    dvl.stl         Nortek DVL1000
    roof.stl        車角 4 個、厚樑 2 支
    handles.stl     把手 2 個（外形照商品照估的）

另外印出每個零件在 FLU 的外框，sim/models/orca_cam 的碰撞外框照它寫。
"""
import os
import struct
import sys

import cadquery as cq
import numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

ORIGIN = np.array([-168.8310777, -5.9325, 0.0])      # 模擬機體的原點在組合件座標 [mm]（sldasm_mesh.py 印的）
FLU = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])   # 列 = 前、左、上
FILES = ('底座_改裝後.STEP', '車頂零件_裝車位置.STEP')
GROUPS = (('DVL1000', 'dvl'), ('corner', 'roof'), ('beam', 'roof'), ('handle', 'handles'), ('', 'base_frame'))
TOL_MM, TOL_RAD = 0.25, 0.35                         # 網格跟曲面最多差多少


def label_name(label):
    n = TDataStd_Name()
    return n.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), n) else '?'


def solids(path):
    """STEP 裡每個零件：[(名稱, 已經擺到定位的形狀)]"""
    doc = TDocStd_Document(TCollection_ExtendedString('step'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.ReadFile(path)
    if not reader.Transfer(doc):
        sys.exit(f'讀不進 {path}')
    out = []

    def walk(label, loc):
        loc = loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
        if XCAFDoc_ShapeTool.IsReference_s(label):
            ref = TDF_Label()
            XCAFDoc_ShapeTool.GetReferredShape_s(label, ref)
            label = ref
        if XCAFDoc_ShapeTool.IsAssembly_s(label):
            seq = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(label, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc)
        else:
            out.append((label_name(label), cq.Shape.cast(XCAFDoc_ShapeTool.GetShape_s(label).Moved(loc))))

    free = TDF_LabelSequence()
    XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()).GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return out


def triangles(shape):
    verts, faces = shape.tessellate(TOL_MM, TOL_RAD)
    v = np.array([p.toTuple() for p in verts])
    return ((v - ORIGIN) @ FLU.T / 1000)[np.array(faces)]


def write_stl(path, t):
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1, keepdims=True)
    keep = size[:, 0] > 1e-14
    t, n = t[keep], n[keep] / size[keep]
    rec = np.zeros(len(t), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'], rec['v'] = n, t
    with open(path, 'wb') as f:
        f.write(b'orca step_mesh.py'.ljust(80, b' ') + struct.pack('<I', len(t)) + rec.tobytes())
    return len(t)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    cad, out = sys.argv[1:]
    groups = {}
    print('# 每個零件在 FLU 的外框 [m]：x、y、z 各是最小、最大')
    for name in FILES:
        for part, shape in solids(os.path.join(cad, '防傾斜零件', name)):
            t = triangles(shape)
            lo, hi = t.min((0, 1)), t.max((0, 1))
            print(f'{part:32s} ' + '  '.join(f'{a:7.4f} {b:7.4f}' for a, b in zip(lo, hi)))
            groups.setdefault(next(g for key, g in GROUPS if part.startswith(key)), []).append(t)
    os.makedirs(out, exist_ok=True)
    print('\n# STL')
    for g, ts in groups.items():
        print(f"{g}.stl：{write_stl(os.path.join(out, g + '.stl'), np.concatenate(ts))} 個三角形")


if __name__ == '__main__':
    main()
