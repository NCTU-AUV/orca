"""stable_boxes.py（穩定的偵測框，只記錄）的測試。最後兩個要 ROS（CI 設 ORCA_REQUIRE_ROS_TESTS=1，缺套件就算失敗），其他不用。"""
import json
import math
import os

import pytest

from orca_mission.perception import Intrinsics
from orca_mission.stable_boxes import FRAME, HOLD, INFO, StableBoxes, bag_files, turned

W, H, FX = 640, 480, 600.0
LENS = Intrinsics(W, H, FX, FX, W / 2, H / 2)
R, B = 'red_flare', 'blue_flare'
DT = 0.08           # HOLD 不是它的整數倍，不會剛好踩在邊界


def box(label=R, score=0.7, u=320.0, v=240.0, w=20.0, h=150.0):
    return label, score, u, v, w, h


def feed(stable, frames, t0=0.0, heading=lambda t: 0.0, lens=LENS):
    """每 DT 秒一幀。→ 每一幀的輸出"""
    return [stable.update(t0 + DT * i, boxes, heading(t0 + DT * i), lens) for i, boxes in enumerate(frames)]


def test_gap_is_filled_and_then_dropped():
    """漏看時用上一個框補，看到的時間留在真的看到那一刻；超過 HOLD 秒就不補。"""
    out = feed(StableBoxes(), [[box(u=300)], [box(u=302, score=0.9)]] + [[]] * 8)
    assert [len(o) for o in out] == [1] * 8 + [0] * 2
    assert {o[0].id for o in out if o} == {1}
    assert out[1][0].seen == DT and all(o[0].seen == DT and o[0].u == pytest.approx(302) for o in out[2:8])
    assert 7 * DT - out[7][0].seen <= HOLD < 8 * DT - out[7][0].seen


def test_real_box_is_not_changed():
    """有框的時候位置、大小照原樣，不平滑；分數是到目前為止最高的。"""
    out = feed(StableBoxes(), [[box(u=300, v=200, w=18, h=140)], [box(score=0.9)], [box(R, 0.55, 310, 210, 22, 160)]])
    b, = out[2]
    assert (b.u, b.v, b.w, b.h, b.score, b.seen) == (310, 210, 22, 160, 0.9, 2 * DT)


def test_low_score_keeps_but_does_not_start():
    low = box(score=0.42)
    assert feed(StableBoxes(), [[low]] * 5) == [[]] * 5
    out = feed(StableBoxes(), [[box()], [box()]] + [[low]] * 20)
    assert all(len(o) == 1 and o[0].seen == pytest.approx(DT * i) and o[0].score == 0.7 for i, o in enumerate(out))
    assert feed(StableBoxes(), [[box()], [box()], [box(score=0.3)]])[2][0].seen == DT      # 太低的不算看到，是補的


def test_single_false_box_is_not_stretched():
    """只閃一下的假框照樣輸出那一幀（不多等），但不補、也不收低分的。隔太久的第二次重新算。"""
    out = feed(StableBoxes(), [[box()], [], [box(score=0.45)], []])
    assert [len(o) for o in out] == [1, 0, 0, 0]
    out = feed(StableBoxes(), [[box()]] + [[]] * 6 + [[box()], []])
    assert [len(o) for o in out] == [1, 0, 0, 0, 0, 0, 0, 1, 0] and out[7][0].id == 2


@pytest.mark.parametrize('rate', [-30.0, 30.0])
def test_prediction_follows_the_heading(rate):
    """補的框照航向移：右轉時東西往左。跟同一個絕對方位的東西實際會在哪一樣，跨過 ±180 度也是。"""
    def heading(t):
        return (170.0 * math.copysign(1, rate) + rate * t + 180) % 360 - 180

    def where(t):
        return W / 2 + FX * math.tan(math.radians(-rate * (t - 0.4)))
    out = feed(StableBoxes(), [[box(u=where(DT * i))] if i < 3 else [] for i in range(7)], heading=heading)
    assert all(o[0].u == pytest.approx(where(DT * i), abs=1e-6) for i, o in enumerate(out))
    assert (out[6][0].u < out[2][0].u) == (rate > 0)
    assert turned(320, 5, LENS) < 320 and turned(320, 100, LENS) == -math.inf and turned(320, -100, LENS) == math.inf


def test_turned_out_of_the_picture():
    """補到畫面邊緣只留畫面內的部分；中心出去就不補。0.5 秒內轉回來還是同一個。"""
    yaw = {0: 0, 1: 0, 2: 1.5, 3: 6, 4: 0}
    out = feed(StableBoxes(), [[box(u=30, w=40)]] * 2 + [[], [], [box(u=30, w=40)]], heading=lambda t: yaw[round(t / DT)])
    left, right = out[2][0].u - out[2][0].w / 2, out[2][0].u + out[2][0].w / 2
    assert left == 0 and 0 < right < 50 and out[2][0].w < 40
    assert out[3] == [] and out[4][0].id == out[0][0].id


def test_same_name_objects_keep_their_ids():
    """兩個紅桶分數輪流比較高、輪流漏看：編號不會換，最高分的那個也不會跳來跳去。"""
    def two(i):
        return [b for k, b in enumerate((box('red_drum', 0.8 - 0.1 * (i % 2), 200 + i, 300, 80, 80),
                                         box('red_drum', 0.65 + 0.1 * (i % 2), 420 - i, 300, 80, 80))) if (i + k) % 5 != 4]
    out = feed(StableBoxes(), [two(i) for i in range(30)])
    assert all(len(o) == 2 for o in out[2:])
    assert {(b.id, b.u < 320) for o in out for b in o} == {(1, True), (2, False)}
    assert {max(o, key=lambda b: b.score).id for o in out[1:]} == {1}


def test_different_names_are_different_objects():
    out = feed(StableBoxes(), [[box(R)], [box(R)], [box(B)], [box(B)]])
    assert [sorted(b.label for b in o) for o in out[2:]] == [[B, R]] * 2 and out[3][1].id != out[3][0].id


def test_nearest_pair_first():
    """兩個都在配對範圍內時，近的先配。"""
    out = feed(StableBoxes(), [[box(u=300), box(u=330)]] * 2 + [[box(u=328), box(u=302)], [box(u=329)]])
    assert {b.id: b.u for b in out[2]} == {1: 302, 2: 328}
    assert {b.id: (b.u, b.seen == 3 * DT) for b in out[3]} == {1: (pytest.approx(302), False), 2: (329, True)}


@pytest.mark.parametrize('heading, lens', [(math.nan, LENS), (0.0, None)])
def test_no_heading_or_camera_info(heading, lens):
    """不知道航向或相機內參：看到的照樣輸出、照樣同一個編號，只是不補。"""
    out = feed(StableBoxes(), [[box()], [box()], [], [box(score=0.45)]], heading=lambda t: heading, lens=lens)
    assert [[b.id for b in o] for o in out] == [[1], [1], [], [1]]


def test_clock_goes_back():
    stable = StableBoxes()
    feed(stable, [[box()]] * 3, t0=100.0)
    assert feed(stable, [[], [box()]], t0=5.0)[0] == [] and stable.tracks[0].box.id == 2


def test_same_camera_as_the_mission():
    """相機的名稱寫在程式裡（不讀設定檔，不用行為樹的套件也能跑），要跟任務程式的一樣。"""
    yaml = pytest.importorskip('yaml')
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'orca.yaml'), encoding='utf-8') as f:
        front = yaml.safe_load(f)['cameras']['front']
    assert (front['frame_id'], front['info_topic']) == (FRAME, INFO)


def test_bag_files(tmp_path):
    """一個檔一個檔、照錄的順序讀。還在錄的資料夾沒有 metadata.yaml；有的話照它寫的，才知道少了哪個檔。"""
    for i in (0, 2, 10, 9, 1):
        (tmp_path / f'bag_{i}.mcap').touch()
    assert [os.path.basename(f) for f in bag_files(str(tmp_path))] == [f'bag_{i}.mcap' for i in (0, 1, 2, 9, 10)]
    assert bag_files(str(tmp_path / 'bag_1.mcap')) == [str(tmp_path / 'bag_1.mcap')]
    (tmp_path / 'metadata.yaml').touch()                # 沒寫完
    assert len(bag_files(str(tmp_path))) == 5
    (tmp_path / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n  relative_file_paths: [bag_0.mcap, bag_1.mcap, gone.mcap]\n')
    assert [os.path.basename(f) for f in bag_files(str(tmp_path))] == ['bag_0.mcap', 'bag_1.mcap', 'gone.mcap']


# ---------- 以下要 ROS ----------

try:
    import rosbag2_py
    from geometry_msgs.msg import Quaternion
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CameraInfo, Imu
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)
needs_ros = pytest.mark.skipif(bool(MISSING), reason=f'要在 mission 容器裡跑：{MISSING}')


def stamped(msg, t, frame_id=''):
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9))
    msg.header.frame_id = frame_id
    return msg


def recording(t0):
    """船右轉 20 度/秒，正前方一根紅桿，第 4、5 幀漏看。→ [(topic, 收到的時間, 訊息)]，照收到的順序"""
    out = [(INFO, t0 - 0.2, CameraInfo(width=W, height=H, k=[float(q) for q in (
        FX, 0, W / 2, 0, FX, H / 2, 0, 0, 1)]))]
    for i in range(-4, 24):                             # ENU：右轉是負的
        yaw = math.radians(-20 * 0.05 * i) / 2
        imu = stamped(Imu(orientation=Quaternion(z=math.sin(yaw), w=math.cos(yaw))), t0 + 0.05 * i)
        out.append(('/mavros/imu/data', t0 + 0.05 * i, imu))
    for i in range(8):
        t = t0 + DT * i
        det = Detection2D(results=[ObjectHypothesisWithPose()])
        det.results[0].hypothesis.class_id, det.results[0].hypothesis.score = R, 0.8
        det.bbox.center.position.x, det.bbox.center.position.y = turned(W / 2, 20 * DT * i, LENS), 240.0
        det.bbox.size_x, det.bbox.size_y = 20.0, 150.0
        out.append(('/detections', t + 0.13, stamped(Detection2DArray(detections=[] if i in (4, 5) else [det]),
                                                     t, FRAME)))
        other = Detection2DArray(detections=[det])      # 底部相機的：不收
        out.append(('/detections', t + 0.14, stamped(other, t, 'bottom_camera_optical_frame')))
    return sorted(out, key=lambda m: m[1])


@needs_ros
def test_messages():
    """發出去的格式：跟 /detections 一樣，補的框 header 的時間是真的看到的那一刻。"""
    from orca_mission.stable_boxes import Feed, to_message
    got = []
    table = Feed().topics()
    for topic, _, m in recording(1800000000.0):
        result = table[topic][1](m)
        if result:
            got.append(to_message(m.header, result[1]))
    assert len(got) == 8 and all(len(m.detections) == 1 for m in got)
    for i, m in enumerate(got):
        d, = m.detections
        assert d.id == '1' and d.results[0].hypothesis.class_id == R and d.results[0].hypothesis.score == 0.8
        assert d.header.frame_id == m.header.frame_id == FRAME
        assert d.bbox.center.position.x == pytest.approx(turned(W / 2, 20 * DT * i, LENS), abs=0.5)
        if i in (4, 5):
            old = got[3].header.stamp
            assert d.header.stamp.sec == old.sec and abs(d.header.stamp.nanosec - old.nanosec) < 1000
        else:
            assert d.header.stamp == m.header.stamp


@needs_ros
def test_replay_a_bag(tmp_path, capsys):
    """照使用者的方式從 rosbag 重算：少一個檔、有一則壞的、沒正常收尾也讀得到。"""
    from orca_mission import stable_boxes
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp_path / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    made = set()
    for topic, t, m in recording(100.0):
        if topic not in made:
            made.add(topic)
            name = f'{type(m).__module__.split(".")[0]}/msg/{type(m).__name__}'
            writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type=name, serialization_format='cdr'))
        writer.write(topic, serialize_message(m), int(t * 1e9))
        if topic == INFO:
            writer.write(topic, serialize_message(m)[:30], int(t * 1e9) + 1)        # 壞掉的一則
    del writer
    meta, out = tmp_path / 'bag' / 'metadata.yaml', tmp_path / 'out.jsonl'
    names = 'relative_file_paths:\n'
    assert names in meta.read_text()
    meta.write_text(meta.read_text().replace(names, names + '    - gone_0.mcap\n'))
    stable_boxes.main(['--bag', str(tmp_path / 'bag'), '--out', str(out)])
    rows = [json.loads(line) for line in out.read_text(encoding='utf-8').splitlines()]
    assert [r['boxes'][0]['seen'] < r['stamp'] for r in rows] == [False] * 4 + [True] * 2 + [False] * 2
    said = capsys.readouterr()
    assert '8 幀，輸出 8 個框，其中 2 個是補的，1 個編號' in said.out and 'gone_0.mcap' in said.err
    assert said.err.count('壞了，跳過') == 1
    meta.unlink()
    stable_boxes.main(['--bag', str(tmp_path / 'bag')])
    assert '8 幀' in capsys.readouterr().out
    with pytest.raises(SystemExit):
        stable_boxes.main(['--bga', 'x'])
