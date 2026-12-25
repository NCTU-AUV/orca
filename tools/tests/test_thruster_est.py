"""tools/fc_logs/thruster_est.py --segment：給了不存在的段落要報錯，不能蓋掉已經算好的 thrusters.csv。

不需要 ROS、pymavlink，.BIN 的內容用假的：python3 -m pytest -q tools/tests/test_thruster_est.py
"""
import csv
import os
import sys
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'fc_logs'))
try:
    import pymavlink.mavutil  # noqa: F401
except ImportError:
    sys.modules['pymavlink'] = types.SimpleNamespace(mavutil=None)      # 只有 read_bin 用到，下面換掉
import thruster_est  # noqa: E402


@pytest.fixture
def run(tmp_path, monkeypatch):
    """→ 函式 (*參數)：跑 thruster_est，回傳 (結束碼, thrusters.csv 的內容)。.BIN 有 100 秒，場次是其中 10～20 秒。"""
    (tmp_path / 'info').mkdir()
    (tmp_path / 'fc_logs').mkdir()
    (tmp_path / 'fc_logs' / '00000001.BIN').touch()
    (tmp_path / 'info' / 'fc_time.csv').write_text(
        'segment,boot_start_s,boot_end_s,offset_s,drift_ppm\n1,10,20,1000,0\n')
    times = [i * 100_000 for i in range(1000)]
    monkeypatch.setattr(thruster_est, 'read_bin', lambda path: (
        [(us, [1600] * 8) for us in times], [], [us for us in times if 10e6 <= us <= 20e6]))
    out = tmp_path / 'fc_logs' / '00000001' / 'thrusters.csv'

    def run(*args):
        monkeypatch.setattr(sys, 'argv', ['thruster_est.py', str(tmp_path), *args])
        return thruster_est.main(), out.read_text() if out.exists() else None
    return run


def test_segment(run):
    code, text = run('--segment', '1')
    times = [float(r['ros_time']) for r in csv.DictReader(text.splitlines())]
    assert code == 0 and 1008.9 < times[0] and times[-1] < 1021.1


@pytest.mark.parametrize('args', [(), ('--all',)])
def test_unknown_segment_is_an_error_and_keeps_the_csv(run, capsys, args):
    _, good = run('--segment', '1')
    capsys.readouterr()
    assert run('--segment', '9', *args) == (1, good)
    assert '對不到 fc_time.csv 的哪一段' in capsys.readouterr().err
