"""tools/hw_tests/motor_test.py 的參數：motor_test.sh 看到 --motors 這個字才做安全檢查，寫法不一樣的要直接報錯，不能照跑。

不需要 ROS、飛控，pymavlink 是假的。在 repo 根目錄：

    python3 -m pytest tools/tests/test_motor_test.py
"""
import importlib.util
import os
import sys
import types

import pytest

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'hw_tests', 'motor_test.py')


class Connected(Exception):
    """參數都收下了，開始連飛控。"""


@pytest.fixture
def main(monkeypatch):
    """→ 函式（參數...）：跑 motor_test.py 的 main()，走到連飛控為止。"""
    fake = types.ModuleType('pymavlink')
    fake.mavutil = types.SimpleNamespace(mavlink=types.SimpleNamespace())
    monkeypatch.setitem(sys.modules, 'pymavlink', fake)
    spec = importlib.util.spec_from_file_location('motor_test', PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    def connect(device):
        raise Connected
    monkeypatch.setattr(module, 'FC', connect)
    monkeypatch.setattr(module.signal, 'signal', lambda *a: None)

    def run(*args):
        monkeypatch.setattr(sys, 'argv', ['motor_test.py', '--device', 'x', *args])
        module.main()
    return run


@pytest.mark.parametrize('args', [[], ['--check'], ['--motors', '1'], ['--motors=1-8', '--pwm', '1450', '--secs', '3']])
def test_accepted(main, args):
    with pytest.raises(Connected):
        main(*args)


@pytest.mark.parametrize('args', [['--motor', '1'], ['--motor=1'], ['--m', '1']])
def test_abbreviation_refused(main, args, capsys):
    """motor_test.sh 攔不到 --motor：照跑的話，任務在跑也會解鎖、轉推進器。"""
    with pytest.raises(SystemExit) as e:
        main(*args)
    assert e.value.code == 2 and f'unrecognized arguments: {args[0]}' in capsys.readouterr().err
