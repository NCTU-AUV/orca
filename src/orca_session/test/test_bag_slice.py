"""bag_slice：切出來的片段缺了一段要講出來，中斷時不能留下看起來像完整的片段。

用 rosbag2_py 產生小的 bag，需要 mcap 外掛（ros-humble-rosbag2-storage-mcap）。缺套件的環境整個檔案跳過；
CI 設 ORCA_REQUIRE_ROS_TESTS=1，缺套件就算失敗。

    cd src/orca_session && python3 -m pytest test
"""
import datetime
import os
import re
import shutil
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

try:
    import rosbag2_py
    from orca_session import bag_slice
    if 'mcap' not in rosbag2_py.get_registered_writers():
        raise ImportError('沒有 rosbag2 的 mcap 外掛')
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在有 rosbag2 的容器裡跑：{MISSING}')

T0 = datetime.datetime(2026, 11, 20, 10, 0, 0).timestamp()
RATE = 20


def make_bag(session, start, seconds, folder=None, number=0, closed=True):
    """T0 之後 start 秒開始、錄了 seconds 秒的 bag，一個 topic、每秒 RATE 筆。回傳 .mcap 的路徑。

    每筆 10 KB：mcap 每約 0.8 MB 寫一塊，要有好幾塊，截斷的檔才讀得到前面的部分。
    """
    begin = T0 + start
    folder = session / (folder or datetime.datetime.fromtimestamp(begin).strftime('bag_%Y%m%d_%H%M%S'))
    folder.mkdir(parents=True, exist_ok=True)
    tmp = session / 'tmp'
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp), storage_id='mcap'),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(name='/chatter', type='std_msgs/msg/String', serialization_format='cdr'))
    for i in range(round(seconds * RATE)):
        writer.write('/chatter', os.urandom(10000), int((begin + i / RATE) * 1e9))
    del writer
    path = folder / f'{folder.name}_{number}.mcap'
    (tmp / 'tmp_0.mcap').rename(path)
    if closed:
        (tmp / 'metadata.yaml').rename(folder / 'metadata.yaml')
    shutil.rmtree(tmp)
    return path


@pytest.fixture
def session(tmp_path):
    path = tmp_path / '20261120_100000'
    path.mkdir()
    return path


@pytest.fixture
def cut(session, monkeypatch, capsys):
    """→ 切 T0 之後 start～end 秒的函式，回傳 (結束碼, stdout, stderr)。"""
    def cut(start, end, name='test', *args):
        monkeypatch.setattr(sys, 'argv', ['bag_slice', str(session), '--start', str(T0 + start), '--end', str(T0 + end),
                                          '--pad', '0', '--name', name, *args])
        code = bag_slice.main()
        return code, *capsys.readouterr()
    return cut


def stamps(session, name='test'):
    """切片裡每筆訊息是 T0 之後幾秒。"""
    assert (session / 'slices' / name / 'metadata.yaml').exists()
    reader = bag_slice.open_reader(str(session / 'slices' / name / f'{name}_0.mcap'))
    out = []
    while reader.has_next():
        out.append(reader.read_next()[2] / 1e9 - T0)
    return out


def missing(err):
    """「注意：HH:MM:SS ～ HH:MM:SS 沒有任何訊息」→ [(T0 之後幾秒, 幾秒)]"""
    def sec(text):
        h, m, s = map(int, text.split(':'))
        return (h - 10) * 3600 + m * 60 + s
    return [(sec(a), sec(b)) for a, b in re.findall(r'注意：([\d:]+) ～ ([\d:]+) 沒有任何訊息', err)]


def test_complete_slice(session, cut):
    """範圍都有資料：沒有警告；只留下切片，metadata.yaml 裡的檔名對得上。"""
    make_bag(session, 0, 20)
    code, out, err = cut(5, 15)
    assert code == 0 and err == '' and '10:00:05 ～ 10:00:15，1 個 topic、201 筆訊息' in out
    got = stamps(session)
    assert len(got) == 201 and got[0] == pytest.approx(5, abs=0.01) and got[-1] == pytest.approx(15, abs=0.01)
    assert os.listdir(session / 'slices') == ['test']
    assert 'test_0.mcap' in (session / 'slices' / 'test' / 'metadata.yaml').read_text()


def test_power_cut(session, cut):
    """錄到一半斷電（檔案不完整、沒有 metadata.yaml），重開後又錄了一個：照切，但要說中間缺了哪一段。"""
    broken = make_bag(session, 0, 30, closed=False)
    os.truncate(broken, broken.stat().st_size // 2)
    make_bag(session, 45, 20)
    code, out, err = cut(2, 60)
    assert code == 0, err
    got = stamps(session)
    before = max(t for t in got if t < 45)
    assert 3 < before < 29 and max(got) > 59
    (a, b), = missing(err)
    assert a == int(before) and b == 45


def test_missing_ends(session, cut):
    """範圍的頭尾沒有資料也要說。"""
    make_bag(session, 10, 10)
    code, _, err = cut(5, 30)
    assert code == 0 and missing(err) == [(5, 10), (19, 30)]


def test_more_than_ten_files(session, cut):
    """錄超過 10 個檔：_10 接在 _9 後面，不能當成中間缺了一段。"""
    for i in range(12):
        make_bag(session, i * 2, 2, folder='bag_20261120_100000', number=i)
    code, _, err = cut(1, 23)
    assert code == 0 and err == ''
    got = stamps(session)
    assert len(got) == 22 * RATE + 1 and got == sorted(got)


def test_nothing_in_range(session, cut):
    make_bag(session, 0, 5)
    code, _, err = cut(100, 110)
    assert code == 1 and '這段時間沒有任何訊息' in err and not (session / 'slices').exists()


def test_interrupted(session, cut, monkeypatch):
    """寫到一半 Ctrl-C：不留下切片，再跑一次就成功。"""
    make_bag(session, 0, 20)
    real = rosbag2_py.SequentialWriter

    class Interrupted(real):
        count = 0

        def write(self, *args):
            self.count += 1
            if self.count == 100:
                raise KeyboardInterrupt
            super().write(*args)
    monkeypatch.setattr(rosbag2_py, 'SequentialWriter', Interrupted)
    with pytest.raises(KeyboardInterrupt):
        cut(0, 19)
    assert os.listdir(session / 'slices') == []
    monkeypatch.setattr(rosbag2_py, 'SequentialWriter', real)
    code, _, err = cut(0, 19)
    assert code == 0 and err == '' and len(stamps(session)) == 19 * RATE + 1
