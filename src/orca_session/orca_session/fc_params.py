"""fc_params：把飛控目前的全部參數存成 .parm。要在有 mavros 的容器（fc_adapter）裡跑。

    ros2 run orca_session fc_params /sessions/<場次>/info/fc_params_start.parm
    ros2 run orca_session fc_params --check /sessions/<場次>/info/fc_params_start.parm

- 格式跟 firmware/ardusub/real.parm 一樣（一行「名稱 值」，照名稱排序，# 開頭是註解），可以直接 diff。
- mavros 把飛控參數存成 /mavros/param 這個節點的 ROS 參數。這裡先呼叫 /mavros/param/pull
  強制從飛控重拉一次（拿到的是當下的值），等拉完再全部讀出來，數量對不上就算失敗。
- 飛控存的是 float32，換成 double 會多出尾數（0.18 → 0.18000000715255737），寫檔時取 7 位有效數字。
- --check：存完再檢查 CRITICAL 那幾個參數，不對的一行一個印在 stdout，結束碼 3（檔案照樣有存）。
  換飛控、重刷韌體、在 QGC 重設參數都會讓它們回到預設值，而程式照樣能跑，只是出事時不會上鎖、或推力少一半。
"""
import argparse
import os
import re
import sys
import time

import rclpy
from mavros_msgs.srv import ParamPull
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, ListParameters

PARAM_NODE = '/mavros/param'
CHUNK = 200     # GetParameters 一次問幾個
FC_NAME = re.compile(r'[A-Z0-9_]+')

# 程式和安全機制（docs/architecture.md）依賴的飛控參數：名稱 → (該有的值, 為什麼)。
# 只放錯了會出事、而且哪一塊飛控都一樣的；要改值時，連同依賴它的程式一起看過
CRITICAL = {
    'FS_PILOT_INPUT': (2, '收不到搖桿指令就上鎖。mavros、auv_adapter 或 Jetson 當掉時靠它'),
    'FS_PILOT_TIMEOUT': (3, '幾秒收不到搖桿指令算斷線'),
    'FS_GCS_ENABLE': (2, '收不到地面站（mavros）的心跳就上鎖'),
    'FS_GCS_TIMEOUT': (5, '幾秒收不到心跳算斷線'),
    'MAV_GCS_SYSID': (255, 'mavros 的 system id。不一樣的話搖桿指令會被默默丟掉'),
    'JS_GAIN_DEFAULT': (1, 'effort 1.0 才是全力，照秒數開的動作才走得到'),
    'FRAME_CONFIG': (2, '8 顆推進器、六自由度的推力分配'),
}
MISMATCH_CODE = 3       # --check 有參數不對時的結束碼


def call(node, client, request, timeout):
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result() if future.done() else None


def fmt(value):
    if value.type == ParameterType.PARAMETER_INTEGER:
        return str(value.integer_value)
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return f'{value.double_value:.7g}'
    return None


def pull(node, timeout):
    """叫 mavros 從飛控重新拉一次全部參數，等拉完。回傳拉到幾個。

    - 一定要 force_pull：不強制的話，mavros 的快取裡只要有東西就馬上回傳成功
      （實測剛連上時只有 1 個也算成功），而且快取不一定是飛控當下的值。
    - mavros 連上飛控約 10 秒後會自己拉一次，正在拉的時候呼叫會回傳失敗，所以隔 2 秒重試到 timeout。
    """
    client = node.create_client(ParamPull, f'{PARAM_NODE}/pull')
    deadline = time.monotonic() + timeout
    while True:
        res = call(node, client, ParamPull.Request(force_pull=True), max(deadline - time.monotonic(), 1.0))
        if res is not None and res.success:
            return res.param_received
        if time.monotonic() > deadline:
            raise RuntimeError(f'{PARAM_NODE}/pull 沒成功（飛控沒連上，或參數一直沒拉完）')
        time.sleep(2.0)


def read_params(node, timeout):
    """回傳 {名稱: 值的字串}；失敗時丟 RuntimeError。"""
    received = pull(node, timeout)
    listing = call(node, node.create_client(ListParameters, f'{PARAM_NODE}/list_parameters'),
                   ListParameters.Request(), timeout)
    if listing is None:
        raise RuntimeError(f'{PARAM_NODE}/list_parameters 沒回應')
    # 飛控參數都是大寫英數字加底線；use_sim_time 這類 ROS 自己的參數不要
    names = sorted(n for n in listing.result.names if FC_NAME.fullmatch(n))
    getter = node.create_client(GetParameters, f'{PARAM_NODE}/get_parameters')
    out = {}
    for i in range(0, len(names), CHUNK):
        part = names[i:i + CHUNK]
        res = call(node, getter, GetParameters.Request(names=part), timeout)
        if res is None:
            raise RuntimeError(f'{PARAM_NODE}/get_parameters 沒回應')
        for name, value in zip(part, res.values):
            text = fmt(value)
            if text is not None:
                out[name] = text
    if len(out) != received:
        raise RuntimeError(f'mavros 說拉到 {received} 個，讀出來是 {len(out)} 個')
    return out


def mismatches(params):
    """params（{名稱: 值的字串}）跟 CRITICAL 不同的，一個一行說明；都對就是空的。"""
    out = []
    for name, (expected, why) in CRITICAL.items():
        if name not in params:
            out.append(f'{name} 飛控上沒有這個參數，應該是 {expected}：{why}')
        elif float(params[name]) != expected:
            out.append(f'{name} 是 {params[name]}，應該是 {expected}：{why}')
    return out


def main():
    ap = argparse.ArgumentParser(description='把飛控的全部參數存成 .parm')
    ap.add_argument('out', help='輸出的 .parm 路徑（資料夾不存在會建立）')
    ap.add_argument('--note', default='', help='寫在檔頭註解的說明')
    ap.add_argument('--check', action='store_true',
                    help=f'存完檢查程式依賴的參數，有不對的就列出來，結束碼 {MISMATCH_CODE}')
    ap.add_argument('--timeout', type=float, default=60.0, help='每個服務呼叫最多等幾秒')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node(f'fc_params_{os.getpid()}')
    try:
        params = read_params(node, args.timeout)
    except RuntimeError as e:
        print(f'讀不到飛控參數：{e}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    tmp = args.out + '.tmp'
    with open(tmp, 'w') as f:
        f.write(f'# 飛控參數快照，{time.strftime("%Y-%m-%d %H:%M:%S")} 經 mavros 讀取，共 {len(params)} 個。'
                f'{args.note}\n')
        for name, text in params.items():
            f.write(f'{name} {text}\n')
    os.replace(tmp, args.out)
    print(f'飛控參數 {len(params)} 個 → {args.out}')
    wrong = mismatches(params) if args.check else []
    for line in wrong:
        print(f'參數不對：{line}')
    return MISMATCH_CODE if wrong else 0


if __name__ == '__main__':
    sys.exit(main())
