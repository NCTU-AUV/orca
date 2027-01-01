"""底部相機往下看桶子的合成圖（Blender bpy）。一個 seed 一張圖。

  python scene.py <輸出資料夾> <種類 r|s|e> <第一個 seed> <張數> [samples]

種類：r = 比賽的一排桶子（綠墊上一藍三紅，畫面裡可能一個或好幾個）
      s = 只有一個桶子（紅或藍，在綠墊上或直接放在池底）
      e = 沒有桶子（只有池底、綠墊、重物、球）
每張輸出 <種類>_<seed>.jpg（camera.py 模擬過相機）和 .json（標註和全部設定）。

桶子的標註是「整個桶口」，超出畫面也照算，不裁到畫面內：
  center = 桶口圓心投影到畫面的位置 [px]，radius = 焦距 × 桶口半徑 / 圓心的深度 [px]
桶子一律純色（比賽的桶子沒有圖案）。看得到卻認不出圓在哪的（只露一小片、只看到一面桶壁）整張丟掉，
不會有「看得到卻沒標」的桶子。

座標 [m]：水面 z = 0，相機往下看；畫面上方 = 船頭 = 相機的 +y，右方 = 右舷 = +x（同 sim/models/orca_cam）。
"""
import colorsys
import hashlib
import json
import math
import os
import sys
import time

os.environ.setdefault('CYCLES_METAL_WORKING_SET_PERCENT', '25')     # Mac：每個程序少占約 7 GB 記憶體，畫面一樣
import bpy                                                          # noqa: E402
import cv2                                                          # noqa: E402
import numpy as np                                                  # noqa: E402
from mathutils import Matrix, Vector                                # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera                                                       # noqa: E402

W, H = 640, 480
KINDS = {'r': 1, 's': 2, 'e': 3}
R = None                        # 這張圖的亂數：東西放哪、什麼顏色
Q = None                        # 另一組亂數：光、表面的細節（改這些不會動到場景的擺法）
FILL = (0.0, 0.0, 0.0)          # 水裡從四面八方來的柔光（每個顏色一個值）

# 標註的門檻
MIN_AREA = 0.012                # 桶子看得到的部分至少佔畫面多少才標；更小的整張丟掉
MIN_RIM_DEG = 14.0              # 桶口看得到幾度的弧就能推圓心
MIN_FLOOR_DEG = 40.0            # 看不到桶口時，桶底的圓要看得到幾度
BALL_MIN_PX = 6.0               # 球的直徑小於這麼多 px 又看得到：整張丟掉


def u(a, b):
    return float(R.uniform(a, b))


def logu(a, b):
    return math.exp(u(math.log(a), math.log(b)))


def chance(p):
    return bool(R.random() < p)


def pick(*items):
    return items[int(R.integers(len(items)))]


def lin(rgb):
    return tuple(c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4 for c in rgb)


def paint(h, s, v):
    """空氣中的顏色（sRGB）：色相 [度]、飽和度、亮度各給一個範圍。"""
    return colorsys.hsv_to_rgb((u(*h) % 360) / 360, u(*s), u(*v))


# ---------------------------------------------------------------- 材質
WET = 1.5 / 1.33                # 塑膠、磁磚泡在水裡：折射率跟水接近，反光只剩空氣中的約十分之一


def mat(name, rgb, rough=.5, spec=.4):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes['Principled BSDF']
    c = lin(rgb)
    b.inputs['Base Color'].default_value = (*c, 1)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Specular IOR Level'].default_value = spec
    b.inputs['IOR'].default_value = WET
    if max(FILL) > 0:
        b.inputs['Emission Color'].default_value = (*[a * f for a, f in zip(c, FILL)], 1)
        b.inputs['Emission Strength'].default_value = 1
    return m


def water_mat(sig, veil):
    """吸收加上固定的微光 = 水下常用的 J·exp(−s·d) + V·(1 − exp(−s·d))。"""
    m = bpy.data.materials.new('water')
    m.use_nodes = True
    n = m.node_tree
    n.nodes.clear()
    d = max(sig)
    out, ab = n.nodes.new('ShaderNodeOutputMaterial'), n.nodes.new('ShaderNodeVolumeAbsorption')
    em, add = n.nodes.new('ShaderNodeEmission'), n.nodes.new('ShaderNodeAddShader')
    ab.inputs['Density'].default_value = d
    ab.inputs['Color'].default_value = (*[1 - x / d for x in sig], 1)
    g = [x * v for x, v in zip(sig, veil)]
    k = max(g)
    em.inputs['Strength'].default_value = k
    em.inputs['Color'].default_value = (*[x / k for x in g], 1)
    n.links.new(ab.outputs[0], add.inputs[0])
    n.links.new(em.outputs[0], add.inputs[1])
    n.links.new(add.outputs[0], out.inputs['Volume'])
    return m


def tile_mat(base, dark, size, share, grout, jitter, line, turn, mid=None, loc=None, sheet=0):
    """磁磚池底：每塊深淺、大小、角度都差一點，縫的寬度和顏色也會變。share 是明顯比較深的比例，其餘從 mid 連續變到 base；
    turn 是磁磚相對世界座標轉幾度；size = (長, 寬)；sheet = 馬賽克一張幾塊（同一張的花色重複貼，張跟張之間的縫比較寬）。"""
    m = bpy.data.materials.new('tile')
    m.use_nodes = True
    n = m.node_tree
    N, L = n.nodes.new, n.links.new

    def V(op, *a):                  # 向量運算
        q = N('ShaderNodeVectorMath')
        q.operation = op
        for k, x in enumerate(a):
            if isinstance(x, bpy.types.NodeSocket):
                L(x, q.inputs[k])
            else:
                q.inputs[k].default_value = x
        return q.outputs[0]

    def F(op, *a):                  # 數字運算
        q = N('ShaderNodeMath')
        q.operation = op
        for k, x in enumerate(a):
            if isinstance(x, bpy.types.NodeSocket):
                L(x, q.inputs[k])
            else:
                q.inputs[k].default_value = x
        return q.outputs[0]

    def noise(at, scale, detail=2):
        q = N('ShaderNodeTexNoise')
        q.inputs['Scale'].default_value, q.inputs['Detail'].default_value = scale, detail
        L(at, q.inputs['Vector'])
        return q.outputs

    def white(at):
        q = N('ShaderNodeTexWhiteNoise')
        q.noise_dimensions = '2D'
        L(at, q.inputs['Vector'])
        return q.outputs

    def split(at):
        q = N('ShaderNodeSeparateXYZ')
        L(at, q.inputs[0])
        return q.outputs

    b = n.nodes['Principled BSDF']
    b.inputs['Roughness'].default_value, b.inputs['IOR'].default_value = .4, WET
    P = N('ShaderNodeNewGeometry').outputs['Position']
    k = float(Q.uniform(.001, .005))            # 整排磁磚不會剛好是直的
    wob = V('MULTIPLY_ADD', noise(P, float(Q.uniform(1.5, 6)))['Color'], (k * 3, k * 3, 0), (-k * 1.5, -k * 1.5, 0))
    mp = N('ShaderNodeMapping')
    mp.vector_type = 'TEXTURE'
    mp.inputs['Rotation'].default_value = (0, 0, math.radians(turn))
    mp.inputs['Location'].default_value = (*loc, .37)
    mp.inputs['Scale'].default_value = (size[0], size[1], 10.)
    L(V('ADD', P, wob), mp.inputs[0])
    cell, at = V('FLOOR', mp.outputs[0]), split(V('FRACTION', mp.outputs[0]))
    own = split(white(V('ADD', cell, (.5, .5, 0)))['Color'])                # 每塊自己的亂數
    first = [0., 0.]
    look = own[2]
    if sheet:
        cm = V('MODULO', V('ADD', cell, (sheet * 500., sheet * 500., 0)), (float(sheet), float(sheet), 1.))
        q = split(cm)
        first = [F('LESS_THAN', q[i], .5) for i in range(2)]                 # 一張的第一排
        look = F('ADD', F('MULTIPLY', white(V('ADD', cm, (.5, .5, 0)))['Value'], .93), F('MULTIPLY', own[2], .07))
    ramp = N('ShaderNodeValToRGB')
    e = ramp.color_ramp

    def f(c, k):
        return (*[min(x * k, 1) for x in lin(c)], 1)

    share = max(share, .001)
    e.elements[0].position, e.elements[0].color = 0, f(dark, .8)
    e.elements[1].position, e.elements[1].color = share, f(dark, 1.25)
    e.elements.new(share + .001).color = f(mid or base, 1 - jitter)
    e.elements.new(1).color = f(base, 1 + jitter)
    L(look, ramp.inputs['Fac'])
    joint = None
    rough = F('ADD', .55, F('MULTIPLY', noise(P, float(Q.uniform(8, 30)))['Fac'], .9))                            # 縫的寬度沿路會變
    spin, wide = float(Q.uniform(.0, .03)), float(Q.uniform(.2, 1.1))
    for i in range(2):
        x = F('ADD', at[i], F('MULTIPLY', F('SUBTRACT', at[1 - i], .5), F('MULTIPLY', F('SUBTRACT', own[1 - i], .5), spin)))
        d = F('MINIMUM', x, F('SUBTRACT', 1., x))
        t = F('MULTIPLY', F('MULTIPLY', F('ADD', 1 - wide / 2, F('MULTIPLY', own[i], wide)), rough), grout / size[i] / 2)
        if sheet:
            t = F('MULTIPLY', t, F('ADD', 1., F('MULTIPLY', F('MULTIPLY', first[i], F('LESS_THAN', at[i], .5)), float(Q.uniform(.5, 2.)))))
        soft = N('ShaderNodeMapRange')          # 縫的邊有一點圓角，不是一刀切
        L(d, soft.inputs[0])
        L(F('MULTIPLY', t, .7), soft.inputs[1])
        L(F('MULTIPLY', t, 1.3), soft.inputs[2])
        soft.inputs[3].default_value, soft.inputs[4].default_value = 1., 0.
        joint = soft.outputs[0] if joint is None else F('MAXIMUM', joint, soft.outputs[0])
    old = N('ShaderNodeVectorMath')             # 縫有的發霉變深、有的泛白
    old.operation, old.inputs[0].default_value = 'SCALE', lin(line)
    dirty = float(Q.uniform(.3, 1.4))
    L(F('ADD', 1 - dirty / 2, F('MULTIPLY', noise(P, float(Q.uniform(2, 9)), 4)['Fac'], dirty)), old.inputs['Scale'])
    mix = N('ShaderNodeMix')
    mix.data_type = 'RGBA'
    L(joint, mix.inputs['Factor'])
    L(ramp.outputs[0], mix.inputs[6])
    L(old.outputs[0], mix.inputs[7])
    L(mix.outputs[2], b.inputs['Base Color'])
    grime(m, [(float(Q.uniform(.8, 3)), float(Q.uniform(.05, .16))), (float(Q.uniform(8, 25)), float(Q.uniform(.02, .07)))])
    return m


def grime(m, layers, bump=0.):
    """在原本的顏色上疊幾層大小不同的深淺：水垢、髒污、布紋。layers = [(每公尺幾個斑, 深淺 ±)]。"""
    n = m.node_tree
    N, L = n.nodes.new, n.links.new
    b, g = n.nodes['Principled BSDF'], N('ShaderNodeNewGeometry')
    i = b.inputs['Base Color']
    last, plain = (i.links[0].from_socket, None) if i.links else (None, tuple(i.default_value))
    for scale, k in layers:
        no, mr, mx = N('ShaderNodeTexNoise'), N('ShaderNodeMapRange'), N('ShaderNodeVectorMath')
        no.inputs['Scale'].default_value, no.inputs['Detail'].default_value, no.inputs['Roughness'].default_value = scale, 5, .65
        no.inputs['Distortion'].default_value = float(Q.uniform(0, 1.2))
        for j, v in zip(range(1, 5), (.3, .7, 1 - 1.6 * k, 1 + k)):
            mr.inputs[j].default_value = v
        mx.operation = 'SCALE'
        L(g.outputs['Position'], no.inputs['Vector'])
        L(no.outputs['Fac'], mr.inputs[0])
        if last is None:
            mx.inputs[0].default_value = plain[:3]
        else:
            L(last, mx.inputs[0])
        L(mr.outputs[0], mx.inputs['Scale'])
        last = mx.outputs[0]
    L(last, i)
    if bump:
        bp = N('ShaderNodeBump')
        bp.inputs['Strength'].default_value, bp.inputs['Distance'].default_value = bump, .0012
        L(no.outputs['Fac'], bp.inputs['Height'])
        L(bp.outputs[0], b.inputs['Normal'])


def streaks(m):
    """布上長長的、暗的髒痕（皺褶裡積的泥、青苔）。"""
    n = m.node_tree
    N, L = n.nodes.new, n.links.new
    b, g, mp, no, mr, mx = n.nodes['Principled BSDF'], *(N('ShaderNode' + k) for k in ('NewGeometry', 'Mapping', 'TexNoise', 'MapRange', 'VectorMath'))
    mp.inputs['Rotation'].default_value, mp.inputs['Scale'].default_value = (0, 0, float(Q.uniform(0, 3.14))), (float(Q.uniform(.4, 1.2)), float(Q.uniform(4, 9)), 1)
    mp.inputs['Location'].default_value = (float(Q.uniform(0, 50)), float(Q.uniform(0, 50)), 0)
    no.inputs['Scale'].default_value, no.inputs['Detail'].default_value, no.inputs['Distortion'].default_value = 1., 6, float(Q.uniform(.3, 1.5))
    for j, v in zip(range(1, 5), (float(Q.uniform(.3, .36)), .46, float(Q.uniform(.5, .9)), 1.)):
        mr.inputs[j].default_value = v
    mx.operation = 'SCALE'
    L(g.outputs['Position'], mp.inputs[0])
    L(mp.outputs[0], no.inputs['Vector'])
    L(no.outputs['Fac'], mr.inputs[0])
    L(b.inputs['Base Color'].links[0].from_socket, mx.inputs[0])
    L(mr.outputs[0], mx.inputs['Scale'])
    L(mx.outputs[0], b.inputs['Base Color'])


def smooth(n, s):
    """平滑的亂數圖，大約 −1～1。"""
    m = max(int(n / s), 2) + 3
    a = cv2.resize(Q.normal(0, 1, (m, m)).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)
    return a / max(float(a.std()), 1e-6) / 2


def worn(c, n=1024):
    """用過的塑膠盆，從正上方貼下去的顏色圖（線性 RGB）：刮痕、磨白、水垢、模具的同心紋和放射紋。c = 原本的顏色（sRGB）。"""
    g, c = Q, np.array(lin(c), np.float32)
    y, x = np.mgrid[:n, :n].astype(np.float32) / (n / 2) - 1
    rad, ang = np.hypot(x, y), np.arctan2(y, x)
    line = lambda m, k: np.convolve(g.normal(0, 1, m), np.ones(k) / math.sqrt(k), 'same')          # noqa: E731
    w = int(g.integers(5, 22))      # 同心紋：1～4 cm 寬，桶底最明顯
    k = 1 + float(g.uniform(.015, .06)) * np.interp(rad, np.linspace(0, 1.5, 300), line(300, w)) * np.clip((1.05 - rad) / .3, .25, 1)
    k = k + float(g.uniform(.0, .02)) * np.interp(ang, np.linspace(-math.pi, math.pi, 240), line(240, 4))   # 放射紋
    k = k + float(g.uniform(.03, .08)) * smooth(n, 260) + float(g.uniform(.01, .04)) * smooth(n, 40) + float(g.uniform(.01, .03)) * smooth(n, 6)
    s = np.zeros((n, n), np.uint8)
    for _ in range(int(math.exp(g.uniform(math.log(4), math.log(90))))):       # 刮痕：很細、很淡，多半短而成群
        p0, a0 = g.uniform(0, n, 2), g.uniform(0, 6.28)
        for _ in range(int(g.integers(1, 5))):
            t = np.linspace(0, math.exp(g.uniform(math.log(8), math.log(130))), 10)
            a = a0 + g.normal(0, .25) + g.normal(0, .003) * t
            p = p0 + g.normal(0, 14, 2) + np.c_[np.cumsum(np.cos(a)), np.cumsum(np.sin(a))] * t[1]
            cv2.polylines(s, [np.round(p * 16).astype(np.int32)], False, int(g.uniform(20, 160)), 1, cv2.LINE_AA, 4)
    s = cv2.GaussianBlur(s.astype(np.float32) / 255, (0, 0), .6) * float(g.uniform(.05, .3))
    s = np.maximum(s, float(g.uniform(0, .05)) * np.clip(smooth(n, 14) + .3, 0, 1) * np.clip((rad - .9) / .08, 0, 1))              # 桶口磨白
    d = float(g.uniform(0, .13)) * np.clip(.5 + smooth(n, 160) + .15 * smooth(n, 20), 0, 1)                                       # 一層薄薄的水垢
    for _ in range(int(math.exp(g.uniform(0, math.log(120))))):                 # 沉在桶裡的沙、碎屑
        q = g.uniform(.0, .7) * n / 2 * np.array((math.cos(t := g.uniform(0, 6.28)), math.sin(t))) + n / 2
        r = int(math.exp(g.uniform(0, math.log(5))))
        x0, y0 = int(q[0]), int(q[1])
        d[y0:y0 + r, x0:x0 + max(r + int(g.integers(-1, 2)), 1)] = float(g.uniform(.2, .8))
    pale, mud = c + (.55 - c) * .55, np.array(lin(tuple(g.uniform((.2, .2, .14), (.55, .55, .45)))), np.float32)
    I = c * np.clip(k, .5, 1.6)[..., None]
    I = I + (pale - I) * s[..., None]
    return np.clip(I + (mud - I) * d[..., None], 0, 1).astype(np.float32)


def dress(m, I, a):
    """把從上面看的顏色圖貼到桶子上（桶子自己的座標，半徑 a 剛好到圖的邊）。"""
    n = m.node_tree
    N, L = n.nodes.new, n.links.new
    im = bpy.data.images.new('worn', I.shape[1], I.shape[0], float_buffer=True, is_data=True)
    im.pixels.foreach_set(np.dstack([I, np.ones(I.shape[:2], np.float32)]).ravel())
    im.update()
    tc, mp, tx = N('ShaderNodeTexCoord'), N('ShaderNodeMapping'), N('ShaderNodeTexImage')
    mp.inputs['Location'].default_value, mp.inputs['Scale'].default_value, tx.image = (.5, .5, 0), (.49 / a, .49 / a, 1), im
    L(tc.outputs['Object'], mp.inputs[0])
    L(mp.outputs[0], tx.inputs['Vector'])
    for q in n.nodes:
        if q.type == 'BSDF_PRINCIPLED':
            L(tx.outputs['Color'], q.inputs['Base Color'])
            no, bp = N('ShaderNodeTexNoise'), N('ShaderNodeBump')       # 塑膠表面不是完全平的
            no.inputs['Scale'].default_value = float(Q.uniform(8, 25))
            bp.inputs['Strength'].default_value, bp.inputs['Distance'].default_value = float(Q.uniform(.1, .5)), .004
            L(tc.outputs['Object'], no.inputs['Vector'])
            L(no.outputs['Fac'], bp.inputs['Height'])
            L(bp.outputs[0], q.inputs['Normal'])
        elif q.type == 'BSDF_TRANSLUCENT':
            L(tx.outputs['Color'], q.inputs['Color'])


# ---------------------------------------------------------------- 形狀
def obj(name, verts, faces, material, smooth=False):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(map(float, v)) for v in verts], [], faces)
    me.update()
    o = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(o)
    if material:
        me.materials.append(material)
    if smooth:
        me.polygons.foreach_set('use_smooth', [True] * len(me.polygons))
    return o


def tube(name, path, radius, material, n=12):
    P, V, F = [Vector(p) for p in path], [], []
    for i, p in enumerate(P):
        t = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
        a = t.cross(Vector((0, 0, 1)) if abs(t.z) < .9 else Vector((1, 0, 0))).normalized()
        b = t.cross(a)
        V += [p + radius * (math.cos(2 * math.pi * k / n) * a + math.sin(2 * math.pi * k / n) * b) for k in range(n)]
    for i in range(len(P) - 1):
        F += [(i * n + k, i * n + (k + 1) % n, (i + 1) * n + (k + 1) % n, (i + 1) * n + k) for k in range(n)]
    F += [tuple(range(n)), tuple(range((len(P) - 1) * n, len(P) * n))]
    return obj(name, V, F, material, True)


def lathe(name, prof, materials, n=128):
    """把 (半徑, 高, 材質編號) 的折線繞 z 軸轉一圈；材質編號是這一點到下一點那一段用的。"""
    V = [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z) for r, z, _ in prof for k in range(n)]
    F = [(i * n + k, i * n + (k + 1) % n, (i + 1) * n + (k + 1) % n, (i + 1) * n + k)
         for i in range(len(prof) - 1) for k in range(n)]
    o = obj(name, V, F, materials[0], True)
    for m in materials[1:]:
        o.data.materials.append(m)
    o.data.polygons.foreach_set('material_index', [prof[i][2] for i in range(len(prof) - 1) for _ in range(n)])
    o.data.set_sharp_from_angle(angle=math.radians(50))
    return o


def box(name, c, s, material):
    x, y, z = [v / 2 for v in s]
    V = [(c[0] + a * x, c[1] + b * y, c[2] + d * z) for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)]
    return obj(name, V, [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)], material)


def lumpy(o, k):
    """把圓滑的形狀弄成不規則：石頭、裝沙的袋子。k = 凹凸佔大小的比例。"""
    n = len(o.data.vertices)
    P = np.empty(n * 3, np.float32)
    o.data.vertices.foreach_get('co', P)
    P = P.reshape(-1, 3)
    d = P / max(float(np.abs(P).max()), 1e-6)
    f = sum(np.sin(d @ Q.normal(0, 1.2 * (1 + i / 3), 3) * 2 + Q.uniform(0, 6.28)) / (1 + i / 2) for i in range(7))
    o.data.vertices.foreach_set('co', (P * (1 + k * f[:, None] / 1.6)).astype(np.float32).ravel())
    o.data.update()
    return o


def bevel(o, w):
    b = o.modifiers.new('b', 'BEVEL')
    b.width, b.segments = w, 3
    return o


# ---------------------------------------------------------------- 場地
def pool_floor(place, depth, size):
    """池底。own：我們練習池的小馬賽克；venue：比賽的新加坡理工學院泳池（25 × 12.5 cm 淺色磚、深色縫、藏青色水道線）；other：別隊的泳池。
    回傳 (磁磚的方向 [度], 磁磚的規格)。"""
    turn, loc, sheet, mid = u(0, 360), (u(0, 1), u(0, 1)), 0, None
    if place == 'own':              # 從近白、淺藍到中藍都有的小方磚，白色填縫
        a, k = u(.018, .03) if chance(.7) else u(.03, .05), u(.85, 1)            # 實拍量到 2 cm
        base = paint((195, 220), (.02, .1), (.93 * k, k))
        mid = paint((203, 217), (.25, .45), (.82 * k, .97 * k))
        dark = paint((208, 222), (.42, .62), (.6 * k, .85 * k))
        t = (base, dark, (a, a * u(1, 1.12)), u(.04, .16), a * u(.05, .1), u(0, .06), (u(.9, 1) * k,) * 3)
        sheet = int(Q.integers(10, 26))
    elif place == 'venue':
        base = paint((185, 205), (.02, .12), (.88, .97))
        t = (base, base, (.252, .125), 0, u(.005, .008), u(.03, .1), tuple(v * u(.25, .5) for v in base))
    elif chance(.3):                # 沒有磁磚：油漆、防水布、水泥；偶爾有一條接縫
        c = pick(paint((185, 212), (.08, .55), (.6, .95)), paint((185, 212), (.08, .55), (.6, .95)), paint((20, 60), (.02, .15), (.5, .85)), (u(.25, .8),) * 3)
        m = mat('plain', c, u(.5, .9), .3)
        mottle(m, u(.02, .1))
        grime(m, [(u(.6, 3), u(.05, .25)), (u(8, 30), u(.03, .15)), (u(80, 300), u(.01, .08))], u(0, .2))
        s = size / 2
        obj('floor', [(-s, -s, -depth), (s, -s, -depth), (s, s, -depth), (-s, s, -depth)], [(0, 1, 2, 3)], m)
        return turn, dict(size=(.25, .25), grout=.004, loc=loc, line=tuple(v * .7 for v in c))
    elif chance(.35):               # 深藍白雜色的小方磚，深色填縫
        a = u(.025, .06)
        t = (paint((200, 215), (.05, .3), (.8, .95)), paint((212, 225), (.6, .9), (.35, .7)), (a, a), u(.2, .5), a * u(.06, .12), u(.05, .2),
             paint((195, 215), (.1, .5), (.3, .6)))
        mid, sheet = paint((205, 218), (.3, .6), (.7, .95)), int(Q.integers(8, 16))
    else:                           # 白色或淺藍的大方磚，縫的顏色不一定
        a = logu(.1, .33)
        base = paint((180, 215), (.0, .3), (.82, .97))
        t = (base, base, (a, a * pick(1., 1., .5)), 0, u(.003, .008), u(.03, .1),
             pick(paint((5, 30), (.3, .6), (.4, .7)), paint((180, 215), (.1, .4), (.25, .6)), (.95,) * 3))
    s = size / 2
    obj('floor', [(-s, -s, -depth), (s, -s, -depth), (s, s, -depth), (-s, s, -depth)], [(0, 1, 2, 3)], tile_mat(*t, turn, mid, loc, sheet))
    return turn, dict(size=t[2], grout=t[4], loc=loc, line=t[6])


def lane(x, turn, tiles, depth, size, place):
    """池底的水道線：深色的磁磚，跟池底的磁磚對齊；離原點大約 x 公尺。"""
    c = paint((210, 232), (.6, .92), (.28, .55)) if place == 'venue' or chance(.4) else (u(.04, .14),) * 3
    a, k = tiles['size'][1], math.radians(turn)
    w = max(round(.25 / a), 1) * a
    y0 = -tiles['loc'][0] * math.sin(k) + tiles['loc'][1] * math.cos(k)     # 磁磚的格線從這裡開始
    y0 += round((x - w / 2 - y0) / a) * a
    line = tiles['line'] if chance(.6) else tuple(min(v * 1.6 + .08, 1) for v in c)
    m = tile_mat(c, c, tiles['size'], 0, tiles['grout'], u(.05, .2), line, turn, None, tiles['loc'])
    s = size / 2
    o = obj('lane', [(-s, y0, 0), (s, y0, 0), (s, y0 + w, 0), (-s, y0 + w, 0)], [(0, 1, 2, 3)], m)
    o.matrix_world = Matrix.Translation((0, 0, -depth + .0008)) @ Matrix.Rotation(k, 4, 'Z')


def mottle(m, k):
    """讓顏色有大片、不規則的深淺（布、舊塑膠）。"""
    n = m.node_tree
    b, no, mul = n.nodes['Principled BSDF'], n.nodes.new('ShaderNodeTexNoise'), n.nodes.new('ShaderNodeMix')
    c = tuple(b.inputs['Base Color'].default_value)
    g = n.nodes.new('ShaderNodeNewGeometry')
    no.inputs['Scale'].default_value, no.inputs['Detail'].default_value = u(2, 7), 4
    mul.data_type = 'RGBA'
    mul.inputs[6].default_value, mul.inputs[7].default_value = [(*[min(v * q, 1) for v in c[:3]], 1) for q in (1 - 3 * k, 1 + 3 * k)]
    n.links.new(g.outputs['Position'], no.inputs['Vector'])
    n.links.new(no.outputs['Fac'], mul.inputs['Factor'])
    n.links.new(mul.outputs[2], b.inputs['Base Color'])


def cloth(cx, cy, lx, ly, yaw, z0, feet, info):
    """綠墊：會皺、會鼓起來的布。feet = [(x, y, 半徑)] 是桶子站的地方，布在那裡是平的（不會穿進桶底）。回傳高度函數。"""
    step = .012
    X, Y = np.meshgrid(np.linspace(-lx / 2, lx / 2, int(lx / step) + 1), np.linspace(-ly / 2, ly / 2, int(ly / step) + 1))
    amp = logu(.006, .035)
    Z = np.zeros_like(X)
    for _ in range(7):              # 大片起伏
        k, a, p = 2 * math.pi / logu(.35, 2.), u(0, 6.28), u(0, 6.28)
        Z += amp * u(.2, 1) * (1 + np.sin(k * (X * math.cos(a) + Y * math.sin(a)) + p)) / 2
    for _ in range(int(R.integers(2, 12) * max(lx * ly / 6, 1))):       # 皺褶：細長的隆起
        x, y, a, L, w = u(-lx / 2, lx / 2), u(-ly / 2, ly / 2), u(0, 3.14), u(.08, .8), logu(.012, .07)
        s, t = (X - x) * math.cos(a) + (Y - y) * math.sin(a), -(X - x) * math.sin(a) + (Y - y) * math.cos(a)
        t = t + .05 * np.sin(s * u(2, 6))
        Z += w * u(.35, 1.2) * np.exp(-(t / w) ** 2) * np.exp(-(s / L) ** 2)
    c, q = math.cos(yaw), math.sin(yaw)
    GX, GY = cx + c * X - q * Y, cy + q * X + c * Y
    for x, y, r in feet:
        Z *= np.clip((np.hypot(GX - x, GY - y) - r) / .12, 0, 1) ** 1.5
    # 折過的痕跡：尖的脊線，長而直
    for _ in range(int(Q.integers(2, 7) * max(lx * ly / 8, .6)) + 1):
        x, y, a, L, w = Q.uniform(-lx / 2, lx / 2), Q.uniform(-ly / 2, ly / 2), Q.uniform(0, 3.14), Q.uniform(.2, 1.2), Q.uniform(.012, .04)
        s, t = (X - x) * math.cos(a) + (Y - y) * math.sin(a), -(X - x) * math.sin(a) + (Y - y) * math.cos(a)
        t = t + .02 * np.sin(s * Q.uniform(3, 9)) + .008 * np.sin(s * Q.uniform(12, 30))
        r = w * Q.uniform(.3, .9) * np.exp(-np.abs(t) / w) * np.exp(-(s / L) ** 4)
        for fx, fy, fr in feet:
            r = r * np.clip((np.hypot(GX - fx, GY - fy) - fr) / .1, 0, 1)
        Z = Z + r
    # 布邊：不直、有的地方翹起來
    edge = np.minimum(np.minimum(X + lx / 2, lx / 2 - X), np.minimum(Y + ly / 2, ly / 2 - Y))
    wave = lambda lo, hi, n: sum(np.sin(2 * math.pi / math.exp(Q.uniform(math.log(lo), math.log(hi))) * (X * math.cos(a) + Y * math.sin(a)) + Q.uniform(0, 6.28)) for a in Q.uniform(0, 6.28, n)) / math.sqrt(n)    # noqa: E731
    lift = float(Q.uniform(.004, .035)) * np.clip(wave(.25, 1.2, 5), 0, 2) * np.exp(-edge / float(Q.uniform(.03, .1)))
    for fx, fy, fr in feet:
        lift = lift * np.clip((np.hypot(GX - fx, GY - fy) - fr) / .1, 0, 1)
    Z = Z * np.clip(edge / .15, .3, 1) + lift + .003
    k = float(Q.uniform(.006, .022))
    near = np.exp(-edge / .3)
    GX, GY = GX + k * wave(.3, 2.5, 5) * near, GY + k * wave(.3, 2.5, 5) * near
    ny, nx = X.shape
    i = np.arange(nx * ny).reshape(ny, nx)
    F = np.stack([i[:-1, :-1], i[:-1, 1:], i[1:, 1:], i[1:, :-1]], -1).reshape(-1, 4)
    col = paint((122, 165), (.42, .76), (.22, .62)) if chance(.84) else pick(paint((72, 105), (.4, .65), (.4, .65)), paint((195, 225), (.3, .7), (.2, .5)), (u(.05, .5),) * 3, paint((25, 50), (.1, .4), (.4, .7)))
    m = mat('mat', col, u(.6, .95), u(.05, .4))
    mottle(m, u(.03, .12))
    # 布紋、起毛、髒污
    grime(m, [(float(Q.uniform(1, 3)), float(Q.uniform(.05, .15))), (float(Q.uniform(15, 50)), float(Q.uniform(.02, .07))), (float(Q.uniform(250, 600)), float(Q.uniform(.01, .05)))], .35)
    if Q.random() < .25:
        streaks(m)
    o = obj('mat', np.stack([GX, GY, z0 + Z], -1).reshape(-1, 3), F.tolist(), m, True)
    info['mat'] = dict(colour=col, size=(lx, ly), centre=(cx, cy), yaw=math.degrees(yaw), amp=amp)
    bpy.context.view_layer.update()

    def height(x, y):
        hit, at, _, _ = o.ray_cast((x, y, 0.), (0., 0., -1.))
        return at.z if hit else z0
    return height


def plate(x, y, z, r=None):
    """壓墊子的黑色槓片：又圓又黑，不能被當成球或桶子。"""
    r, t, hole = r or u(.09, .18), u(.018, .04), u(.012, .026)
    m = mat('plate', (u(.02, .12),) * 3, u(.4, .8))
    grime(m, [(float(Q.uniform(6, 20)), float(Q.uniform(.1, .5))), (float(Q.uniform(40, 120)), float(Q.uniform(.05, .3)))])         # 磨損、鏽、泥
    o = lathe('plate', [(hole, t, 0), (hole * 2, t, 0), (hole * 2.2, t * .7, 0), (r * .8, t * .7, 0), (r * .84, t, 0),
                        (r, t * .95, 0), (r, 0, 0)], [m], 64)
    o.matrix_world = Matrix.Translation((x, y, z)) @ Matrix.Rotation(u(-.012, .012), 4, 'X')
    return o


# ---------------------------------------------------------------- 桶子、球
def drum_colour(kind):
    """純色，但實物的紅、藍不會剛好是規則書上的顏色：偏暗、偏橘、褪色、深藍都有。"""
    if kind == 'blue_drum':
        return paint((212, 237), (.78, .97), (.42, .85)) if chance(.8) else paint((203, 232), (.6, .85), (.55, .92))
    c = paint((1, 13), (.8, .97), (.5, .85)) if chance(.5) else paint((-2, 15), (.7, .94), (.27, .5))
    if Q.random() < .4:             # 2022 年的紅桶偏橘、很亮
        c = colorsys.hsv_to_rgb(Q.uniform(5, 16) / 360, Q.uniform(.8, .95), Q.uniform(.6, .95))
    return c


def plastic(name, c, rough, spec, through):
    """薄塑膠：一部分光會穿過去，所以桶壁（外面有光）比貼著池底的桶底亮。"""
    m = mat(name, c, rough, spec)
    if through:
        n = m.node_tree
        mix, t = n.nodes.new('ShaderNodeMixShader'), n.nodes.new('ShaderNodeBsdfTranslucent')
        t.inputs['Color'].default_value = (*lin(tuple(v + (1 - v) * .18 for v in c)), 1)
        mix.inputs[0].default_value = through
        n.links.new(n.nodes['Principled BSDF'].outputs[0], mix.inputs[1])
        n.links.new(t.outputs[0], mix.inputs[2])
        n.links.new(mix.outputs[0], n.nodes['Material Output'].inputs['Surface'])
    return m


def drum(kind, x, y, ground, info):
    """塑膠盆：桶口外徑約 60 cm、深約 30 cm，上寬下窄，桶口有外翻的邊。回傳標註用的資料。"""
    k = info['scale']
    a = .3 * k * u(.94, 1.1)        # 桶口外緣的半徑（規則 60 cm；2022 空拍照量到約 67 cm，含模糊）
    b, h, t, lip, lh = a * (u(.74, .86) if chance(.6) else u(.62, .92)), .3 * k * u(.8, 1.1), u(.004, .008), u(.008, .025) * k, u(.006, .02)
    c = drum_colour(kind)
    rough, spec = u(.25, .65), u(.25, .55)
    dark = kind == 'red_drum' and chance(.25)       # 外面幾乎是黑的（2017 年照片）：不透光
    through = 0 if dark or chance(.5) else u(.1, .35)
    m = plastic(kind, c, rough, spec, through)
    dress(m, worn(c), a)
    w = a - lip                     # 桶壁上緣的外側半徑
    step, corner = u(.5, .85), u(.008, .05)              # 桶底淺淺的凸紋；桶底到桶壁的圓角
    run = math.hypot(w - b, h)      # 桶壁方向（單位向量 dx, dz）
    dx, dz = (w - b) / run, h / run
    bend = [(b - t - corner * (1 - k) ** 2 + corner * dx * k * k, t + corner * dz * k * k, 0) for k in np.linspace(0, 1, 7)]
    collar, wide = [(w - t, h - lh, 0)], Q.random() < .65
    ledge = chance(.75)
    if ledge and not (wide and Q.random() < .8):                 # 多數的盆子在桶口下面有一圈台階，從上面看是第二個同心圓
        hs, k = h * u(.72, .88), u(.006, .018)
        wall = b + dx * hs / dz     # 這個高度的桶壁
        collar = [(wall - t - k, hs, 0), (wall - t - k * .2, hs + .004, 0), (wall - t, hs + .012, 0), (w - t, h - lh, 0)]
    prof = [(1e-4, t + .003, 0), ((b - t - corner) * step, t + .003, 0), ((b - t - corner) * step + .006, t, 0), *bend,
            *collar, (w - t + .002, h - .002, 0), (w, h, 0), (a - .003, h, 0), (a, h - .003, 0), (a, h - lh, 0)]
    crest, brim = (a - .004, h), h
    if wide:                        # 2022 年比賽的桶子：桶口是一圈寬 2～4 cm、圓圓的邊，比桶壁亮很多
        lw, e = Q.uniform(.018, .042), Q.uniform(.007, .016)
        brim, mid = h - e, a - lw / 2
        while collar and collar[-1][1] > h - .05:
            collar.pop()
        i = a - lw - t
        arc = [(mid - lw / 2 * math.cos(q), brim + e * math.sin(q), 0) for q in np.linspace(0, math.pi, 15)]
        prof = [*prof[:3], *bend, *collar, (i - (w - b) * .1, h * .88, 0), (i, brim - .014, 0), (i + t * .3, brim - .006, 0), *arc, (a, brim - lh * .5, 0)]
        w, crest = a - .006, (mid, h)
    if through:                     # 透光的只做一層皮，光只穿一次
        o = lathe('drum', prof, [m])
    else:
        outer = mat('outer', tuple(v * u(.15, .5) for v in c), rough, spec) if dark else m
        o = lathe('drum', prof + [(a - .003, prof[-1][1], 1), (w - .003, prof[-1][1], 1), (b, .002, 1), (1e-4, 0, 1)], [m, outer])
    oval, bent, p1, p2 = Q.uniform(0, .006), Q.uniform(0, .0035), Q.uniform(0, 3.14), Q.uniform(0, 6.28)       # 塑膠盆會有一點橢圓、桶口不完全平
    for v in o.data.vertices:
        th, k = math.atan2(v.co.y, v.co.x), (v.co.z / h) ** 2
        e = 1 + oval * math.cos(2 * (th - p1))
        v.co.x, v.co.y, v.co.z = v.co.x * e, v.co.y * e, v.co.z + bent * k * math.cos(2 * th + p2)
    parts = [o]
    if chance(.4):                  # 兩邊的把手
        k_mat = m if chance(.8) else mat('grip', (u(.05, .9),) * 3, .5)
        g, out, th = u(.05, .09), u(.015, .04), u(.004, .008)
        z0 = h - (.02 if wide else lh * .6)
        for q in (0, math.pi):
            P = [(a - .012 + (out + .012) * math.sin(k * math.pi / 28) ** .6, q + g / a * math.cos(k * math.pi / 28), z0 - .012 * math.sin(k * math.pi / 28)) for k in range(29)]
            parts.append(tube('grip', [(r * math.cos(v), r * math.sin(v), w1) for r, v, w1 in P], th, k_mat, 16))
    if chance(.5):                  # 用繩子掛在桶口外面的小重物（2017 年照片）
        q = u(0, 6.28)
        g = mat('sinker', (u(.15, .6) if Q.random() < .5 else float(Q.uniform(.02, .1)),) * 3, .7)
        s3 = (u(.03, .06), u(.03, .06), u(.05, .09))
        if Q.random() < .6:         # 裝沙或鉛的袋子、不規則的重物
            e = lumpy(lathe('sinker', [(max(.5 * math.sin(math.pi * i / 14), 1e-5), -.5 * math.cos(math.pi * i / 14), 0) for i in range(15)], [g], 28), .28)
            e.data.transform(Matrix.Diagonal((*[v * 1.15 for v in s3], 1)))
        else:
            e = bevel(box('sinker', (0, 0, 0), s3, g), .008)
        e.matrix_world = Matrix.Rotation(q, 4, 'Z') @ Matrix.Translation((a + .035, 0, h - u(.08, .14)))
        parts += [e, tube('cord', [(( w - .01) * math.cos(q), (w - .01) * math.sin(q), h + .003),
                                   ((a + .006) * math.cos(q), (a + .006) * math.sin(q), h + .003),
                                   ((a + .03) * math.cos(q), (a + .03) * math.sin(q), h - .06)], .003, g, 6)]
    for _ in range(int(Q.integers(0, 4))):          # 穿過桶口綁著的繩子、束帶：線頭軟軟地垂在外面
        q, L = Q.uniform(0, 6.28), Q.uniform(.02, .09)
        k = mat('tie', tuple(Q.uniform((.6, .62, .62), (.88,) * 3)) if Q.random() < .6 else tuple(Q.uniform((.08, .2, .45), (.3, .5, .85))) if Q.random() < .6 else (.05,) * 3, .6)
        lw = a - w if wide else lip
        loop = [(a - .004 - lw * 1.3 * (1 - math.cos(v)) / 2 - .002, h + .004 * math.sin(v)) for v in np.linspace(math.pi, 0, 7)]
        th, r, z1, v = Q.uniform(.0008, .0018), *loop[-1], q
        P = [(r1, q, z2) for r1, z2 in loop]
        turn, fall = Q.normal(0, .5), Q.uniform(.2, 1.1)
        for _ in range(14):
            turn += Q.normal(0, .25)
            r, v, z1 = r + L / 14 * math.cos(turn), v + L / 14 * math.sin(turn) / a, z1 - L / 14 * fall
            P.append((r, v, z1))
        parts.append(tube('tie', [(r1 * math.cos(v1), r1 * math.sin(v1), z2) for r1, v1, z2 in P], th, k, 8))
    d = dict(kind=kind, colour=c, a=a, b=b, h=brim, t=t, crest=crest, wide=bool(wide), inside=None)          # h = 桶口最外圈的高度
    if chance(.35):                 # 桶底壓重物（不是圖案）：黑色圓盤、石頭、磚塊，別隊的實拍都有
        k, px, py = pick('disc', 'disc', 'stone', 'stone', 'block'), *polar(u(0, max(b - .16, .01)))
        if k == 'disc':
            e = plate(px * .6, py * .6, t + .004, u(.05, .1))
            e.name = 'weight'
            parts.append(e)
        elif k == 'block':
            e = bevel(box('weight', (0, 0, 0), (u(.07, .18), u(.07, .14), u(.025, .07)), mat('weight', (logu(.06, .9),) * 3, u(.4, .8))), .006)
            e.matrix_world = Matrix.Translation((px, py, t + .04)) @ Matrix.Rotation(u(0, 6.28), 4, 'Z')
            parts.append(e)
        else:
            g = mat('stone', paint((10, 40), (.05, .3), (.2, .55)), .85)
            mottle(g, .15)
            for _ in range(int(R.integers(1, 4))):
                q, th = u(.022, .05), u(.012, .025)
                x1, y1 = polar(u(0, max(b - t - corner - .06, .01)))
                e = lathe('weight', [(max(q * math.sin(math.pi * i / 12), 1e-5), -th * math.cos(math.pi * i / 12), 0) for i in range(13)], [g], 24)
                lumpy(e, .16)
                e.matrix_world = Matrix.Translation((x1, y1, t + th + .002)) @ Matrix.Rotation(u(0, 6.28), 4, 'Z') @ Matrix.Diagonal((1, u(.6, 1), 1, 1))
                parts.append(e)
        d['inside'] = k
    lean = math.radians(min(abs(R.normal(0, 1.5)), 4))              # 站得有點歪：最低的一邊剛好碰到地，不會陷下去
    M = (Matrix.Translation((x, y, ground + b * math.sin(lean))) @ Matrix.Rotation(u(0, 6.28), 4, 'Z') @ Matrix.Rotation(lean, 4, 'X')
         @ Matrix.Rotation(u(0, 6.28), 4, 'Z'))
    for p in parts:
        p.matrix_world = M @ p.matrix_world
        p['drum'] = info['n_drums']
    info['n_drums'] += 1
    d.update(parts=parts, M=M)
    return d


def polar(r):
    a = u(0, 6.28)
    return r * math.cos(a), r * math.sin(a)


def pinger(d):
    """裝在一個紅桶上的 45 kHz 聲學信標：約 3.5 × 11 cm 的圓柱，位置規則沒說。"""
    a, r, L = u(0, 6.28), u(.014, .02), u(.09, .14)
    m = mat('pinger', pick((.5, .51, .53), (.38, .39, .4), (.1, .1, .1), (.8, .4, .12)), .45)
    grime(m, [(60., .25), (300., .15)])
    if d['h'] > .2 and chance(.5):  # 掛在桶壁內側
        k = (d['a'] + d['b']) / 2 - .035
        p = [(k * math.cos(a), k * math.sin(a), d['h'] * .5 - L / 2), (k * math.cos(a), k * math.sin(a), d['h'] * .5 + L / 2)]
    else:                           # 躺在桶底
        x, y = polar(u(0, max(d['b'] - .1, .01)))
        p = [(x - L / 2 * math.cos(a), y - L / 2 * math.sin(a), d['t'] + r + .004), (x + L / 2 * math.cos(a), y + L / 2 * math.sin(a), d['t'] + r + .004)]
    o = tube('pinger', p, r, m, 20)
    o.matrix_world = d['M'] @ o.matrix_world
    o['drum'] = d['parts'][0]['drum']
    d['inside'] = 'pinger'


def ball(p, r, info):
    """投下去的球：規則 3.5～4.5 cm、200 g 以內；黑、灰、鋼、鏽鐵。"""
    look = pick('steel', 'steel', 'grey', 'black', 'rust')
    c = dict(steel=(u(.2, .45),) * 3, grey=(u(.12, .36),) * 3, black=(u(.02, .12),) * 3, rust=paint((8, 28), (.3, .7), (.15, .45)))[look]
    m = mat('ball', c, u(.3, .55) if look == 'steel' else u(.4, .8), .3)
    if look == 'steel':
        m.node_tree.nodes['Principled BSDF'].inputs['Metallic'].default_value = u(.3, .8)
        m.node_tree.nodes['Principled BSDF'].inputs['Emission Strength'].default_value = .4
    n = 24
    o = lathe('ball', [(max(r * math.sin(math.pi * i / n), 1e-5), -r * math.cos(math.pi * i / n), 0) for i in range(n + 1)], [m], 48)
    o.matrix_world = Matrix.Translation(p)
    info['balls'].append(dict(look=look, colour=c, r=r, at=tuple(p), where=None))
    return o, r


def clutter(eye, near, free, height, depth, p, info):
    """不是桶子的東西，有紅有藍、有圓有方：排水孔、浮板、潛水環、捲起來的繩子、旗桿、膠帶、蓋子。模型要學會不把它們當桶子。"""
    info['clutter'] = []
    if not chance(p):
        return
    for _ in range(int(R.integers(1, 4))):
        kind = pick('drain', 'board', 'board', 'hoop', 'coil', 'pole', 'pole', 'tape', 'lid')
        c = pick(paint((-5, 14), (.7, .95), (.35, .9)), paint((208, 235), (.65, .95), (.35, .9)), paint((45, 58), (.7, .95), (.6, .95)), paint((18, 32), (.8, .95), (.7, .95)),
                 (u(.75, .95),) * 3, (u(.03, .15),) * 3, paint((90, 150), (.5, .8), (.3, .7)))
        m, strong = mat('thing', c, u(.35, .8)), c[2] > 1.4 * c[0] or c[0] > 1.8 * max(c[1:])        # strong = 紅色或藍色：太大的圓片會跟桶子分不清，做小一點
        r = dict(drain=u(.07, .16), board=u(.1, .24), hoop=u(.06, .13 if strong else .28), coil=u(.1, .25), pole=u(.08, .16), tape=.05, lid=u(.035, .06) if strong else u(.04, .2))[kind]
        for _ in range(12):
            x, y = near()
            if free(x, y, r + .02) and (r < .1 or height(x, y) == -depth) and (kind != 'pole' or math.hypot(x - eye.x, y - eye.y) > .4):
                break
        else:
            continue
        z, turn = height(x, y) + .002, u(0, 6.28)
        put = lambda o: setattr(o, 'matrix_world', Matrix.Translation((x, y, z)) @ Matrix.Rotation(turn, 4, 'Z') @ o.matrix_world)         # noqa: E731
        if kind == 'drain':
            g = mat('drain', pick((u(.6, .9),) * 3, (u(.3, .55),) * 3, (u(.08, .2),) * 3), .5)
            if chance(.6):
                n = int(R.integers(4, 9))
                put(lathe('drain', [(max(r * i / (2 * n), 1e-4), .006 if i % 2 else .001, 0) for i in range(2 * n)] + [(r, .006, 0), (r, 0, 0)], [g], 48))
            else:
                for i in range(7):
                    put(box('drain', (0, (i - 3) * r * .28, .003), (2 * r, r * .16, .006), g))
        elif kind == 'board':
            put(bevel(box('board', (0, 0, .012), (r * 1.7, r * u(.5, 1.1), u(.008, .022)), m), .003))
        elif kind == 'hoop':
            k = u(.005, .014)
            put(tube('hoop', [(r * math.cos(v), r * math.sin(v), k) for v in np.linspace(0, 2 * math.pi, 49)], k, m, 10))
        elif kind == 'coil':
            k, n, r0 = u(.004, .01), u(2.5, 5), r * u(.4, .7)
            put(tube('coil', [((r0 + (r - r0) * v) * math.cos(v * n * 6.28), (r0 + (r - r0) * v) * math.sin(v * n * 6.28) * u(.97, 1.03), k * (1 + (i % 3) * .4)) for i, v in enumerate(np.linspace(0, 1, 160))], k, m, 8))
        elif kind == 'pole':        # 旗桿：從上面看是一個底座加一根朝相機來的桿子
            g = mat('base', pick((u(.7, .95),) * 3, (u(.05, .3),) * 3), .6)
            put(lathe('base', [(1e-4, .03, 0), (r, .03, 0), (r, 0, 0)], [g], 40) if chance(.5) else box('base', (0, 0, .015), (1.6 * r, 1.6 * r, .03), g))
            put(tube('pole', [(0, 0, .02), (u(-.05, .05), u(-.05, .05), u(.4, max(min(depth - .35, 1.5), .5)))], u(.012, .03), m, 20))
        elif kind == 'tape':
            put(box('tape', (0, 0, 0), (u(.3, 2.5), u(.03, .06), .0012), m))
        else:
            put(lathe('lid', [(1e-4, .004, 0), (r * .8, .004, 0), (r * .86, .012, 0), (r, .01, 0), (r, 0, 0)], [m], 48))
        info['clutter'].append(kind)


# ---------------------------------------------------------------- 光
NET = 4.                        # 光網圖案每 4 m 重複一次


def light_net(depth, n=1024):
    """太陽光穿過波浪、在池底聚成的光網：真的讓光線經過隨機波浪的水面折射，數每一格落到幾條。回傳 n × n 的亮度，平均 1。"""
    m = 3 * n
    q = np.arange(m, dtype=np.float32) * (2 * math.pi / m)          # 一個週期
    gx, gy = np.zeros((m, m), np.float32), np.zeros((m, m), np.float32)
    main, spread, slope = u(0, 6.28), u(.2, 1.1), logu(.03, .1)       # 2018 年比賽的俯視影片：光紋細長、大致平行
    short, waves = logu(.045, .16), 60
    for _ in range(waves):
        k, a = NET / logu(short, 1.6), main + R.normal(0, spread)
        kx, ky = round(k * math.cos(a)), round(k * math.sin(a))     # 整數個波，圖案才能無縫重複
        h = math.hypot(kx, ky)
        if h == 0:
            continue
        # sin(kx·x + ky·y + p) 拆成 x、y 兩部分相乘，比整張算快很多
        p, w = u(0, 6.28), slope * math.sqrt(2 / waves) / h
        sx, cx, sy, cy = np.sin(kx * q + p), np.cos(kx * q + p), np.sin(ky * q)[:, None], np.cos(ky * q)[:, None]
        wave = cx * cy - sx * sy
        gx += (w * kx) * wave
        gy += (w * ky) * wave
    bend = (1 - 1 / 1.33) * depth * n / NET                         # 斜率 → 池底偏移幾格
    g = np.arange(m, dtype=np.float32) / 3
    x, y = np.floor(g[None] - bend * gx).astype(np.int32) % n, np.floor(g[:, None] - bend * gy).astype(np.int32) % n
    I = np.bincount((y * n + x).ravel(), minlength=n * n).reshape(n, n).astype(np.float32)
    I = cv2.GaussianBlur(np.pad(I, 16, mode='wrap'), (0, 0), u(.7, 1.8))[16:-16, 16:-16]
    return I / I.mean()


def sunshine(day, ratio, v, s, depth):
    """強太陽穿過波浪：水面上放一張透光的遮罩，光照光網的圖案通過，池底、墊子、桶子上都會有。ratio = 太陽直射 ÷ 天光。"""
    I, top = light_net(depth), 6.
    I = np.clip(I / top, 0, 1)
    im = bpy.data.images.new('net', len(I), len(I), float_buffer=True, is_data=True)
    im.pixels.foreach_set(np.dstack([I, I, I, np.ones_like(I)]).astype(np.float32).ravel())
    im.update()
    l = bpy.data.lights.new('sun', 'SUN')
    l.energy, l.angle = ratio * math.pi * day * top, .004
    o = bpy.data.objects.new('sun', l)
    bpy.context.collection.objects.link(o)
    o.rotation_euler = v.to_track_quat('Z', 'Y').to_euler()
    m = bpy.data.materials.new('net')
    m.use_nodes = True
    n = m.node_tree
    n.nodes.clear()
    N, L = n.nodes.new, n.links.new
    g, sc, tx, t, q = (N('ShaderNode' + k) for k in ('NewGeometry', 'VectorMath', 'TexImage', 'BsdfTransparent', 'OutputMaterial'))
    sc.operation, sc.inputs['Scale'].default_value, tx.image = 'SCALE', 1 / NET, im
    L(g.outputs['Position'], sc.inputs[0])
    L(sc.outputs[0], tx.inputs['Vector'])
    L(tx.outputs['Color'], t.inputs['Color'])
    L(t.outputs[0], q.inputs['Surface'])
    p = obj('sunmask', [(-s, -s, .5), (s, -s, .5), (s, s, .5), (-s, s, .5)], [(0, 1, 2, 3)], m)
    p.visible_camera = p.visible_diffuse = p.visible_glossy = p.visible_transmission = p.visible_volume_scatter = False


def window(n, bg, day, sig, depth):
    """從水裡往上看的天空：全部擠在頭頂 48.6 度的圓裡（更斜的光進不來），圓外面是水面反射回來的池底。天空也不是一樣亮：一邊有屋頂、樹、牆。"""
    N, L = n.nodes.new, n.links.new
    tc, sp, mr, no, br, mx = (N('ShaderNode' + k) for k in ('TexCoord', 'SeparateXYZ', 'MapRange', 'TexNoise', 'MapRange', 'Mix'))
    c, wave = math.cos(math.radians(48.6)), float(Q.uniform(.04, .16))         # 有波浪時邊緣是糊的
    mr.interpolation_type = 'SMOOTHSTEP'
    mr.inputs[1].default_value, mr.inputs[2].default_value = c - wave, c + wave
    L(tc.outputs['Generated'], sp.inputs[0])
    L(sp.outputs['Z'], mr.inputs[0])
    no.noise_dimensions = '4D'
    no.inputs['W'].default_value, no.inputs['Scale'].default_value, no.inputs['Detail'].default_value = float(Q.uniform(0, 99)), float(Q.uniform(.8, 2.2)), 1
    L(tc.outputs['Generated'], no.inputs['Vector'])
    k = float(Q.uniform(.2, .95))   # 亮的一邊跟暗的一邊差多少
    for j, v in zip(range(1, 5), (.3, .7, 1.77 * day * (1 - k), 1.77 * day * (1 + k))):
        br.inputs[j].default_value = v
    L(no.outputs['Fac'], br.inputs[0])
    back = np.exp(-np.array(sig) * (depth + 1.5)) * float(Q.uniform(.15, .4)) * day
    mx.data_type = 'RGBA'
    mx.inputs[6].default_value = (*back, 1)
    L(mr.outputs[0], mx.inputs['Factor'])
    L(br.outputs[0], mx.inputs[7])
    L(mx.outputs[2], bg.inputs[0])
    bg.inputs[1].default_value = 1


def light_and_water(depth, size, info):
    """天光、水、（有時）強太陽或一盞燈。要在建物件之前先呼叫 water_numbers 決定 FILL。"""
    w = info['water']
    s = bpy.context.scene
    world = bpy.data.worlds.new('w')
    s.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes['Background']
    window(world.node_tree, bg, w['day'], w['sigma'], depth)
    o = box('water', (0, 0, -depth / 2 + .02), (size + 2, size + 2, depth + .1), water_mat(w['sigma'], w['veil']))
    o.visible_shadow = True
    if w['sun']:
        v = Vector((u(-.65, .65), u(-.65, .65), 1)).normalized()
        sunshine(w['day'], w['sun'], v, size / 2 + 2, depth)
    elif chance(.75):                # 陰天的太陽、泳池的燈：柔和但有方向，光滑的桶壁會有亮點
        l = bpy.data.lights.new('lamp', 'SUN')
        l.energy, l.angle = u(.3, 2.8) * w['day'], logu(.25, 1.)
        q = bpy.data.objects.new('lamp', l)
        bpy.context.collection.objects.link(q)
        q.rotation_euler = (u(-.54, .54), u(-.54, .54), 0)         # 折射以後不會很斜


def haze(day, sig, depth, k):
    """無限遠的水的顏色，讓「開闊水域 ÷ 3 m 外的池底」跟實拍一樣（沿用資格門那次重訓的做法和數字）。"""
    t = (min(max(math.exp(R.normal(math.log(.33), .4)), .12), .65), u(.55, .85))
    v = [q * k * day * math.exp(-s * (depth + 3)) / (1 - q * (1 - math.exp(-3 * s))) for q, s in zip(t, sig[1:])]
    return .02 * v[0], *v


def water_numbers(info):
    global FILL
    clear, day = math.exp(R.normal(0, .3)), logu(1.2, 4.5)
    g = (.18 if chance(.15) else .12) * clear
    if Q.random() < .15:            # 混濁
        g *= Q.uniform(1.4, 2.6)
    sig = (g * u(2., 5), g, g * (u(.45, 1.2) if Q.random() < .85 else Q.uniform(1.2, 2.)))     # 藍光也被吃掉的水看起來偏綠
    sun = logu(.4, 1.8) if chance(dict(own=0, venue=.2, other=.35)[info['place']]) else 0.
    veil = haze(day * (1 + .6 * sun), sig, info['depth'], .85)
    k = u(.02, .18)
    # 水裡散射的光很少；太多的話陰影會被洗掉，看起來像貼上去的
    k *= .15
    FILL = tuple(day * (1 + .5 * sun) * k * math.exp(-1.2 * v) for v in sig)
    info['water'] = dict(sigma=sig, veil=veil, day=day, sun=sun, fill=FILL)


# ---------------------------------------------------------------- 相機、標註
def make_camera(eye, yaw, pitch, roll, f):
    cd = bpy.data.cameras.new('c')
    cd.sensor_width, cd.lens, cd.clip_start = 36, f * 36 / W, .01
    cam = bpy.data.objects.new('c', cd)
    bpy.context.collection.objects.link(cam)
    bpy.context.scene.camera = cam
    cam.matrix_world = Matrix.Translation(eye) @ rotation(yaw, pitch, roll)
    return cam


def rotation(yaw, pitch, roll):
    return Matrix.Rotation(yaw, 4, 'Z') @ Matrix.Rotation(pitch, 4, 'X') @ Matrix.Rotation(roll, 4, 'Y')


def project(M, f, P):
    """世界座標 → 畫面 (u, v) 和深度。M = 相機的 matrix_world 反矩陣。"""
    C = np.asarray(P, float) @ M[:3, :3].T + M[:3, 3]
    z = -C[:, 2]
    s = np.where(np.abs(z) < 1e-6, 1e-6, z)
    return W / 2 + f * C[:, 0] / s, H / 2 - f * C[:, 1] / s, z


def inside(x, y, m=0):
    return (x >= m) & (x < W - m) & (y >= m) & (y < H - m)


def longest(ok):
    """一圈裡看得到的度數（不用連續：左右兩段弧合起來更好推圓心）。"""
    return 360. * float(np.mean(ok))


class Eye:
    """用射線看相機到底看到什麼：不受顏色、光線影響。"""

    def __init__(self, cam, f):
        self.f, self.M = f, np.array(cam.matrix_world.inverted())
        self.eye, self.R = cam.matrix_world.translation.copy(), cam.matrix_world.to_3x3()
        self.dg = bpy.context.evaluated_depsgraph_get()

    def cast(self, d, far=50.):
        hit, at, _, _, ob, _ = bpy.context.scene.ray_cast(self.dg, self.eye, d.normalized(), distance=far)
        return (ob, (at - self.eye).length) if hit else (None, far)

    def grid(self, step=8):
        """每 step px 一條射線 → 看到的物件（二維陣列）。"""
        out = np.empty((H // step, W // step), object)
        for j in range(H // step):
            for i in range(W // step):
                x, y = (i + .5) * step, (j + .5) * step
                out[j, i] = self.cast(self.R @ Vector(((x - W / 2) / self.f, -(y - H / 2) / self.f, -1)))[0]
        return out

    def ring(self, M, r, z, tol, mouth=None):
        """桶子上半徑 r、高 z 的圓有幾度在畫面裡而且沒被擋住。mouth = (半徑, 高)：視線還要穿過桶口（桶底離外壁只有幾 mm，光看距離會隔著桶壁也算看到）。"""
        a = np.arange(240) * 2 * math.pi / 240
        P = np.c_[r * np.cos(a), r * np.sin(a), np.full(240, z), np.ones(240)] @ np.array(M).T
        x, y, d = project(self.M, self.f, P[:, :3])
        ok = (d > .02) & inside(x, y, 3)
        if mouth:
            e = np.array(M.inverted() @ self.eye)
            k = (mouth[1] - z) / max(e[2] - z, 1e-6)
            ok &= (e[2] > mouth[1]) & (np.hypot(r * np.cos(a) * (1 - k) + e[0] * k, r * np.sin(a) * (1 - k) + e[1] * k) < mouth[0])
        for i in np.flatnonzero(ok):
            v = Vector(P[i, :3]) - self.eye
            ok[i] = self.cast(v, v.length + .01)[1] > v.length - tol
        return longest(ok)


def label_drum(e, d, grid, info):
    """→ (標註, None) 或 (None, 丟掉整張的原因)；完全看不到時 (None, None)。"""
    k = d['parts'][0]['drum']
    area = float(np.mean([[o is not None and o.get('drum', -1) == k for o in row] for row in grid]))
    M, c = d['M'], d['M'] @ Vector((0, 0, d['h']))
    rim = e.ring(M, *d['crest'], .02)
    if area == 0 and rim == 0:
        return None, None
    x, y, z = project(e.M, e.f, [c])
    if z[0] < .05:
        return None, '桶口跟相機一樣高'
    bottom = e.ring(M, d['b'] - d['t'], d['t'] + .012, .02, (d['a'], d['h']))
    if area < MIN_AREA:
        return None, '桶子只露一小片'
    if rim < MIN_RIM_DEG and bottom < MIN_FLOOR_DEG:
        return None, '看不出桶口的圓在哪'
    r = e.f * d['a'] / float(z[0])
    a = np.arange(360) * math.pi / 180
    P = np.c_[d['a'] * np.cos(a), d['a'] * np.sin(a), np.full(360, d['h']), np.ones(360)] @ np.array(M).T
    px, py, pz = project(e.M, e.f, P[:, :3])
    own = [float(px.min()), float(py.min()), float(px.max()), float(py.max())] if pz.min() > .02 else None
    return dict(cls=d['kind'], center=(float(x[0]), float(y[0])), radius=r, depth=float(z[0]), area=area, rim_deg=rim,
                bottom_deg=bottom, center_in=bool(inside(x, y)[0]), rim_box=own, colour=d['colour'], inside=d['inside']), None


def label_ball(e, o, r, where):
    c = o.matrix_world.translation
    x, y, z = project(e.M, e.f, [c])
    if z[0] < .03:
        return None, None
    q = e.f * r / float(z[0])
    if not (-q < x[0] < W + q and -q < y[0] < H + q):
        return None, None
    n = 0
    for i in range(61):             # 球面上朝相機的點看得到幾成
        a, k = i * 2.4, math.sqrt((i + .5) / 61) * .93
        px, py = x[0] + q * k * math.cos(a), y[0] + q * k * math.sin(a)
        if inside(px, py):
            n += e.cast(e.R @ Vector(((px - W / 2) / e.f, -(py - H / 2) / e.f, -1)))[0] == o
    if n == 0:                      # 圓心在畫面外：可能還露出一條細邊，整張丟掉；在畫面裡就是被桶子擋住了
        return None, None if inside(x, y)[0] else '球只露一條邊'
    if n < 43 or 2 * q < BALL_MIN_PX:
        return None, '球太小或被擋住'
    return dict(cls='ball', center=(float(x[0]), float(y[0])), radius=q, depth=float(z[0]), visible=n / 61, where=where), None


# ---------------------------------------------------------------- 組一個場景
def hfov():
    """水下的水平視角 [度]。"""
    return u(*camera.HFOV) if chance(.65) else u(*camera.HFOV_WIDE)


def aim(f, h, r, pitch, roll, yaw, kind):
    """決定桶口圓心要出現在畫面哪裡（可以在畫面外），反推相機相對圓心的水平位置。h = 相機比桶口高多少。"""
    q = f * r / h
    mode = str(R.choice(['centre', 'cut', 'free', 'peek'], p=[.22, .44, .14, .2]))
    if mode == 'centre':            # 快對準了
        k = pick(.05, .16) * W
        c = (W / 2 + R.normal(0, k), H / 2 + R.normal(0, k))
    elif mode == 'peek':            # 桶子只從畫面邊緣露出一段
        a, d = u(0, 6.28), logu(25, 170)
        x, y = math.cos(a), math.sin(a)
        e = min((W / 2) / max(abs(x), 1e-6), (H / 2) / max(abs(y), 1e-6))           # 往這個方向走多遠會碰到畫面邊緣
        k = e - d + q
        c = (W / 2 + k * x, H / 2 + k * y)
    else:                           # 先挑畫面裡一點當桶口上的點，圓心就在離它約一個半徑的地方
        p, a, k = (u(0, W), u(0, H)), u(0, 6.28), u(.8, 1.02) if mode == 'cut' else u(0, 1.)
        c = (p[0] + k * q * math.cos(a), p[1] + k * q * math.sin(a))
    v = rotation(yaw, pitch, roll).to_3x3() @ Vector(((c[0] - W / 2) / f, -(c[1] - H / 2) / f, -1))
    if v.z > -.15:
        return None, mode
    return (v.x * h / -v.z, v.y * h / -v.z), mode


def build(kind, info):
    """→ (相機, 焦距, 桶子, 球)，或字串（這個 seed 不能用的原因）。"""
    place = info['place'] = str(R.choice(['own', 'venue', 'other'], p=[.27, .36, .37]))
    depth = u(1.9, 2.1) if place == 'venue' else u(1.1, 2.1)
    size = 14.
    info.update(depth=depth, n_drums=0, balls=[], kind=kind)
    water_numbers(info)
    f = W / 2 / math.tan(math.radians(hfov()) / 2)
    turn, tiles = pool_floor(place, depth, size)

    # 桶子站在哪
    row = kind == 'r' or (kind == 'e' and chance(.5))
    line = math.radians(turn) + (R.normal(0, .03) if place == 'venue' or chance(.6) else u(0, 6.28))
    if place == 'venue' or chance(.35):             # 比賽時墊子跟水道線平行，線離墊子中心約 1.65 m
        lane(pick(-1, 1) * (u(1.4, 1.9) if row else u(-1.8, 1.8)), turn, tiles, depth, size, place)
    scale = info['scale'] = 1. if chance(.65) else u(.56, .95)      # 練習用的桶子比較小（我們的約 35 cm）
    if row:
        near = chance(.72)          # 比賽的間距約 1.7～2.3 m；多數的圖排近一點，畫面裡才會同時有兩三個
        if chance(.3):              # 不排成一列，隨便散著放
            n, at = int(R.integers(2, 6)), []
            for _ in range(300):
                q = (u(-1.3, 1.3) * scale, u(-.8, .8) * scale)
                if len(at) < n and all(math.hypot(q[0] - a, q[1] - b) > .74 * scale for a, b in at):
                    at.append(q)
        else:
            at = np.cumsum([0, *[(u(.72, 1.25) if near else u(1.6, 2.35)) * scale for _ in range(3)]])
            at = [(x, R.normal(0, .1)) for x in at - at.mean()]
        xs = np.array([x for x, _ in at])
        spots = [(x * math.cos(line) - y * math.sin(line), x * math.sin(line) + y * math.cos(line)) for x, y in at]
        blue = int(R.integers(len(at)))
        kinds = ['blue_drum' if i == blue else 'red_drum' for i in range(len(at))]
        if chance(.3):
            kinds = [pick('blue_drum', 'red_drum') for _ in at]
    else:
        spots, kinds = [(0., 0.)], [pick('red_drum', 'blue_drum')]
    on_mat = chance(.75) if row else chance(.5)
    feet = [(x, y, .3 * scale) for x, y in spots] if kind != 'e' else []
    plates = []
    height = lambda x, y: -depth                                                        # noqa: E731
    if on_mat:
        lx, ly = (max(8., np.ptp(xs) + 1.2), 2.) if row else (u(1.6, 5), u(1.2, 2.6))
        off = (0, u(-.25, .25)) if row else (u(-1, 1) * (lx / 2 - .5), u(-1, 1) * (ly / 2 - .45))
        cx, cy = off[0] * math.cos(line) - off[1] * math.sin(line), off[0] * math.sin(line) + off[1] * math.cos(line)
        for i in range(-1, 2):
            for j in (-1, 1):
                a, b = i * (lx / 2 - u(.12, .3)), j * (ly / 2 - u(.1, .25))
                x, y = cx + a * math.cos(line) - b * math.sin(line), cy + a * math.sin(line) + b * math.cos(line)
                if chance(.85) and all(math.hypot(x - q[0], y - q[1]) > .56 for q in feet):
                    plates.append((x, y, u(.09, .18)))
        height = cloth(cx, cy, lx, ly, line, -depth, feet + [(x, y, r + .05) for x, y, r in plates], info)
        for x, y, r in plates:
            plate(x, y, height(x, y) + .001, r)
    drums = []
    if kind != 'e':
        drums = [drum(k, x, y, height(x, y) + .001, info) for k, (x, y) in zip(kinds, spots)]
        reds = [d for d in drums if d['kind'] == 'red_drum' and d['inside'] is None]
        if reds and chance(.5):
            pinger(reds[int(R.integers(len(reds)))])

    # 相機
    pitch, roll = [math.radians(camera.tilt(R)) for _ in range(2)]
    yaw = u(0, 6.28)
    target = int(R.integers(len(spots)))
    if row and chance(.45) and 'blue_drum' in kinds:
        target = kinds.index('blue_drum')
    a0 = drums[target]['a'] if drums else .3
    c0 = drums[target]['M'] @ Vector((0, 0, drums[target]['h'])) if drums else Vector((*spots[target], .3 - depth))
    top = -c0.z                     # 桶口的水深
    h = logu(max(.17, f * a0 / 850), max(min(top - .12, 1.9), .3))
    between = row and len(spots) > 1 and chance(.6)     # 船在兩個桶子中間
    if not between and chance(.12):                     # 貼得很近：桶子占滿畫面，幾乎看不到桶口
        h = max(.17, f * a0 / 850) * u(1, 1.4)
    elif between or chance(.2):       # 高一點，比較容易同時看到好幾個
        h = max(h, u(.7, 1) * (top - .12))
    go, mode = aim(f, h, a0, pitch, roll, yaw, kind)
    if go is None:
        return '相機歪太多'
    if between:
        o = min((q for i, q in enumerate(spots) if i != target), key=lambda q: math.hypot(q[0] - spots[target][0], q[1] - spots[target][1]))
        k, mode = u(.25, .75), 'between'
        eye = Vector((c0.x + k * (o[0] - c0.x) + R.normal(0, .15), c0.y + k * (o[1] - c0.y) + R.normal(0, .15), c0.z + h))
    else:
        eye = Vector((c0.x - go[0], c0.y - go[1], c0.z + h))
    if eye.z > -.08 or max(abs(eye.x), abs(eye.y)) > size / 2 - 1.2:
        return '相機不在水裡'
    cam = make_camera(eye, yaw, pitch, roll, f)
    info.update(on_mat=on_mat, aim=mode, f=f, hfov=math.degrees(2 * math.atan(W / 2 / f)), eye=tuple(eye), above_rim=h,
                yaw=math.degrees(yaw), pitch=math.degrees(pitch), roll=math.degrees(roll))

    # 船身：相機看不到自己，但會在池底留下影子
    dark = mat('hull', (.1, .1, .1))
    hx, hy, hz = u(.16, .26), u(.25, .4), u(.1, .2)
    hull = [tube('hull', [(0, -hy * .8, .3), (0, hy * .8, .3)], u(.06, .11), dark), *[box('hull', (q * hx, 0, .3), (.015, 2 * hy, 2 * hz), dark) for q in (-1, 1)],
            *[tube('hull', [(q * (hx + .07), w * hy * .7, .27), (q * (hx + .07), w * hy * .7, .35)], .045, dark) for q in (-1, 1) for w in (-1, 1)]]
    # 船身是實心的：靠近時整片柔柔地變暗，不是兩條影子
    hull.append(box('hull', (0, 0, .33), (1.7 * hx, 1.7 * hy, .12), dark))
    shift = Matrix.Translation((u(-.1, .1), u(-.25, .25), 0))
    for o in hull:
        o.matrix_world = cam.matrix_world @ shift @ o.matrix_world
        o.visible_camera = False

    # 墊子旁的槓片、池底的東西
    def free(x, y, r):
        return all(math.hypot(x - a, y - b) > r + .38 for a, b, _ in feet) and all(math.hypot(x - a, y - b) > r + c for a, b, c in plates)

    def near():
        """相機看得到的地方附近。"""
        w = (eye.z + depth) * W / 2 / f * 1.3
        return eye.x + u(-w, w), eye.y + u(-w, w)

    if chance(.2 if kind != 'e' else .45):
        x, y = near()
        if free(x, y, .18) and height(x, y) == -depth:                      # 放在布上會翹起來，只放在池底
            plate(x, y, -depth)
    clutter(eye, near, free, height, depth, .9 if kind == 'e' else .35, info)
    if chance(.12):                 # 池底的電纜
        x, y = near()
        a, b, c = u(0, 6.28), u(.1, .5), u(1, 3)
        P = [(x + s * math.cos(a) - b * math.sin(c * s) * math.sin(a), y + s * math.sin(a) + b * math.sin(c * s) * math.cos(a)) for s in np.linspace(-2, 2, 60)]
        if all(free(*p, .03) for p in P):
            tube('cable', [(*p, height(*p) + .012) for p in P], u(.003, .008), mat('cable', pick((.03, .03, .03), (.8, .5, .1), (.85, .85, .8)), .5), 8)
    if chance(.3) or Q.random() < .5:                  # 沙、葉子、線頭
        dirt = mat('dirt', (u(.05, .25), u(.05, .2), u(.03, .15)) if Q.random() < .6 else tuple(Q.uniform((.35, .38, .35), (.7, .72, .68))), .9)
        for _ in range(int(R.integers(3, 25))):
            x, y = near()
            if free(x, y, .02):
                r = logu(.0015, .008)
                o = lathe('dirt', [(1e-4, .002, 0), (r, .001, 0)], [dirt], 7)
                o.matrix_world = Matrix.Translation((x, y, height(x, y) + .002)) @ Matrix.Diagonal((1, u(.3, 1), 1, 1))

    # 球：桶底、正在往下掉、沒投進
    balls = []
    if chance(.5 if kind != 'e' else .3):
        where = str(R.choice(['in', 'fall', 'miss'], p=[.55, .2, .25])) if drums else pick('miss', 'fall')
        r0 = u(.0175, .0225)
        if where == 'in' and drums[target]['inside'] is None:
            d = drums[target]
            k = d['b'] - d['t'] - .03
            x, y = polar(k * (math.sqrt(u(0, 1)) if chance(.7) else 1))
            p = d['M'] @ Vector((x, y, d['t'] + .002 + r0))
        elif where == 'fall':       # 從船底掉到桶口、桶底之間
            s = u(.4, .95)
            g = c0 + Vector((*polar(u(0, .2)), -.25 * s))
            p = eye.lerp(g, s) + Vector((*polar(u(0, .05)), 0))
        else:
            where = 'miss'
            for _ in range(30):     # 可以貼著桶子，但不能卡在桶壁、槓片裡
                x, y = near()
                if (all(math.hypot(x - c.x, y - c.y) > d['a'] + r0 + .01 for d in drums for c in (d['M'] @ Vector((0, 0, d['h'])), d['M'].translation))
                        and all(math.hypot(x - a, y - b) > r0 + c + .01 for a, b, c in plates)):
                    break
            else:
                return '球沒地方放'
            p = Vector((x, y, height(x, y) + r0))
        o, r = ball(p, r0, info)
        info['balls'][-1]['where'] = where
        balls.append((o, r, where))
    light_and_water(depth, size, info)
    return cam, f, drums, balls


def colour_ok(I, boxes, grid_ids):
    """紅桶、藍桶、球在最後的照片裡看得出來嗎？藍桶看中位數要偏藍；紅桶常常很暗、又罩著一層藍霧，
    有一成左右的地方還偏紅就認得出來（門檻用 141 個紅桶、138 個藍桶對過，兩邊都不會認錯）。"""
    J = cv2.blur(I, (5, 5)).astype(float)
    lab = cv2.cvtColor(cv2.GaussianBlur(I, (0, 0), 1).astype(np.float32) / 255, cv2.COLOR_RGB2LAB)
    step = H // grid_ids.shape[0]
    v, x = np.mgrid[:H, :W]
    for b in boxes:
        if b['cls'] == 'ball':
            r = np.hypot(x - b['center'][0], v - b['center'][1]) / b['radius']
            a, c = lab[r < .8], lab[(r > 1.3) & (r < 2.2)]
            b['contrast'] = float(np.linalg.norm(a.mean(0) - c.mean(0))) if len(a) and len(c) else 99.
            if b['contrast'] < 18:
                return '球幾乎看不見'
            continue
        j, i = np.nonzero(grid_ids == b['id'])
        P = J[(j * step + step // 2), (i * step + step // 2)]
        c = np.median(P, 0)
        b['seen_rgb'], b['red_share'] = [round(float(q)) for q in c], float(np.mean(P[:, 0] > 1.1 * P[:, 1:].max(1) + 2))
        r, g, bl = c
        blue = bl - r > 40 and bl - g > 6
        red = b['red_share'] > .08 or bl - r < 14                        # 比賽現場的紅桶在水下常常接近黑色
        if not (blue if b['cls'] == 'blue_drum' else red):
            return f"{b['cls']} 的顏色認不出來 {b['seen_rgb']}"
    return None


def render(path, samples, seed):
    s = bpy.context.scene
    s.render.engine = 'CYCLES'
    c = s.cycles
    prefs = bpy.context.preferences.addons['cycles'].preferences
    for t in ('METAL', 'OPTIX', 'CUDA', 'HIP'):
        try:
            prefs.compute_device_type = t
        except TypeError:
            continue
        prefs.get_devices()
        if any(d.type == t for d in prefs.devices):
            for d in prefs.devices:
                d.use = d.type == t
            c.device = 'GPU'
            break
    c.samples, c.use_denoising, c.denoiser, c.seed = samples, True, 'OPENIMAGEDENOISE', seed
    c.max_bounces, c.diffuse_bounces, c.glossy_bounces, c.transmission_bounces, c.transparent_max_bounces, c.volume_bounces = 8, 5, 2, 3, 6, 0
    c.caustics_reflective = c.caustics_refractive = False
    s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = W, H, 100
    s.view_settings.view_transform = 'Raw'
    s.render.image_settings.file_format, s.render.image_settings.color_depth, s.render.filepath = 'OPEN_EXR', '32', path + '.exr'
    for _ in range(3):              # GPU 偶爾第一張是全黑的
        bpy.ops.render.render(write_still=True)
        im = bpy.data.images.load(path + '.exr')
        a = np.empty(W * H * 4, np.float32)
        im.colorspace_settings.name = 'Non-Color'
        im.pixels.foreach_get(a)
        bpy.data.images.remove(im)
        os.remove(path + '.exr')
        if a.max() > .01:
            return a.reshape(H, W, 4)[::-1, :, :3]
    raise RuntimeError('連續三次算出全黑的圖')


def picture(kind, seed, out, samples):
    """→ None（成功）或丟掉的原因。"""
    global R, Q, FILL
    R, Q, FILL = np.random.default_rng([seed, KINDS[kind]]), np.random.default_rng([seed, KINDS[kind], 11]), (0., 0., 0.)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    info = dict(seed=seed)
    b = build(kind, info)
    if isinstance(b, str):
        return b
    cam, f, drums, balls = b
    bpy.context.view_layer.update()
    hidden = [o for o in bpy.data.objects if o.name.startswith(('water', 'sunmask', 'hull'))]
    for o in hidden:
        o.hide_viewport = True
    bpy.context.view_layer.update()
    e = Eye(cam, f)
    if (hit := e.cast(Vector((0, 0, -1)), 5.))[1] < .06:
        return '相機貼到東西'
    grid, boxes = e.grid(), []
    for d in drums:
        lab, why = label_drum(e, d, grid, info)
        if why:
            return why
        if lab:
            boxes.append(dict(lab, id=int(d['parts'][0]['drum'])))
    for o, r, where in balls:
        lab, why = label_ball(e, o, r, where)
        if why:
            return why
        if lab:
            boxes.append(lab)
    if kind != 'e' and not any(b['cls'] != 'ball' for b in boxes):
        return '畫面裡沒有桶子'
    for o in hidden:
        o.hide_viewport = False
    name = f'{out}/{kind}_{seed:07}'
    L = render(name, samples, seed)
    g = np.random.default_rng([seed, KINDS[kind], 7])
    w = info['water']               # 白色磁磚在池底看起來的亮度和顏色
    white = tuple(.8 * w['day'] * (1 + .4 * w['sun']) * math.exp(-v * (info['depth'] + info['above_rim'] + .3)) for v in w['sigma'])
    I, info['camera'] = camera.shoot(L, g, white, camera.settings(g, info['place']))
    ids = np.array([[-1 if o is None else o.get('drum', -1) for o in row] for row in grid])
    if why := colour_ok(I, boxes, ids):
        return why
    info.update(boxes=boxes, width=W, height=H, samples=samples, code=CODE)
    cv2.imwrite(name + '.jpg', I[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
    with open(name + '.json.tmp', 'w') as fp:
        json.dump(info, fp, indent=1, default=float)
    os.replace(name + '.json.tmp', name + '.json')
    return None


CODE = hashlib.sha1(open(__file__, 'rb').read() + open(camera.__file__, 'rb').read()).hexdigest()[:10]

if __name__ == '__main__':
    out, kind, seed, n = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    samples, done = int(sys.argv[5]) if len(sys.argv) > 5 else 24, 0
    os.makedirs(out, exist_ok=True)
    while done < n:
        if os.path.exists(f'{out}/{kind}_{seed:07}.json'):          # 上次中斷前已經算好的
            done, seed = done + 1, seed + 1
            continue
        t = time.time()
        why = picture(kind, seed, out, samples)
        print('RESULT', kind, seed, why or f'ok {time.time() - t:.1f}s', flush=True)
        done, seed = done + (why is None), seed + 1
