"""fc_params --check：程式依賴的飛控參數不對要列出來、用結束碼 3 告訴 deploy/lib/session.sh，而且快照照樣要存。

要有 rclpy、mavros_msgs，缺套件的環境整個檔案跳過；CI 設 ORCA_REQUIRE_ROS_TESTS=1，缺套件就算失敗。不用連飛控。

    cd src/orca_session && python3 -m pytest test
"""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

try:
    from orca_session import fc_params
    MISSING = ''
except ImportError as e:
    if os.environ.get('ORCA_REQUIRE_ROS_TESTS') == '1':
        raise
    MISSING = str(e)

# 不用 pytest.importorskip，理由見 src/orca_mission/test/test_interrupt.py
pytestmark = pytest.mark.skipif(bool(MISSING), reason=f'要在有 mavros_msgs 的容器裡跑：{MISSING}')

FIRMWARE = os.path.join(HERE, '../../../firmware/ardusub')


def load(name):
    """.parm → {名稱: 值的字串}"""
    with open(os.path.join(FIRMWARE, name), encoding='utf-8') as f:
        return dict(line.split() for line in f if line.strip() and not line.startswith('#'))


@pytest.mark.parametrize('name', ['real.parm', 'archive/cuav-v5.parm'])
def test_our_boards_pass(name):
    assert fc_params.mismatches(load(name)) == []


@pytest.mark.parametrize('name, value', [('JS_GAIN_DEFAULT', '0.5'), ('FS_PILOT_INPUT', '0'), ('MAV_GCS_SYSID', None)])
def test_one_wrong(name, value):
    """改掉或拿掉一個（None）：只列出那一個，說明裡有現在的值和該有的值。"""
    params = load('real.parm')
    del params[name]
    if value is not None:
        params[name] = value
    wrong = fc_params.mismatches(params)
    assert len(wrong) == 1 and wrong[0].startswith(f'{name} ')
    assert f'應該是 {fc_params.CRITICAL[name][0]}：' in wrong[0] and (value is None or f'是 {value}，' in wrong[0])


def test_value_format():
    """mavros 給整數或 double 都可能，數值一樣就算對。"""
    params = load('real.parm')
    params.update(FS_PILOT_INPUT='2.0', JS_GAIN_DEFAULT='1', FS_GCS_TIMEOUT='5.000000')
    assert fc_params.mismatches(params) == []


@pytest.mark.parametrize('flags, gain, code', [
    (['--check'], '0.5', 3), (['--check'], '1', 0), ([], '0.5', 0)], ids=['wrong', 'right', 'no_check'])
def test_exit_code(monkeypatch, tmp_path, capsys, flags, gain, code):
    params = {**load('real.parm'), 'JS_GAIN_DEFAULT': gain}
    out = tmp_path / 'info' / 'fc_params_start.parm'
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr(fc_params, 'read_params', lambda node, timeout: params)
    monkeypatch.setattr(sys, 'argv', ['fc_params', *flags, str(out)])
    assert fc_params.main() == code
    assert load(str(out)) == params
    lines = [line for line in capsys.readouterr().out.splitlines() if line.startswith('參數不對：')]
    assert len(lines) == (code == 3) and all('JS_GAIN_DEFAULT 是 0.5' in line for line in lines)


def test_read_failure_is_not_a_mismatch(monkeypatch, tmp_path):
    """讀不到參數是另一種結束碼：上層要能分辨「沒拍到」和「參數不對」。"""
    def fail(node, timeout):
        raise RuntimeError('飛控沒連上')
    out = tmp_path / 'fc_params_start.parm'
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr(fc_params, 'read_params', fail)
    monkeypatch.setattr(sys, 'argv', ['fc_params', '--check', str(out)])
    assert fc_params.main() == 1 and not out.exists()
