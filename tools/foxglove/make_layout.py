#!/usr/bin/env python3
"""產生 Foxglove layout：
    orca_mission_v2.json     看 rosbag，也看 Jetson 的即時畫面（deploy/view.sh）
    orca_sim_poolside.json   模擬用：從泳池邊看進去的畫面，配上船上的兩台相機

    python3 tools/foxglove/make_layout.py      # 改了這個檔或 *.ts 之後重新產生

Foxglove：右上角 layout 選單 → Import from file… → 選 tools/foxglove/orca_mission_v2.json，
再開 deploy/sim/logs/bag/<樹>_<時間>/ 裡的 .mcap。

orca_mission_v2.json 三個分頁：
- 即時：只用飛控（mavros）、kill switch 和相機的 topic，不靠 /mission/status，沒跑任務時也看得到。
  前視影像；kill switch、飛控連線、解鎖、模式的燈號；深度、姿態、航向、送給飛控的搖桿量、
  推進器 PWM、電池；/rosout（含飛控的 STATUSTEXT，例如 PreArm 錯誤）。曲線只顯示最近 30 秒
- 過門：前視、底部畫好框的影像，行為樹節點／飛控模式／解鎖／有沒有看到門，
  各類別辨識物的偏移、各類別的辨識分數、推力
- 飛控、log：航向、深度、/studio_script/mission 整筆、/mavros/state、/rosout

orca_sim_poolside.json 只有一頁：左邊大圖是池邊的固定相機（/poolside_camera/image/compressed，模擬才有，
sim/models/poolside_cam），下面是行為樹節點和深度；右邊是前視、底部畫好框的影像。
2026-12-31 以前錄的 bag 沒有池邊相機，左邊會是空的。

/mission/status 是 JSON 字串，/detections 是陣列，Plot 都不能直接用，所以 layout 裡帶三個 User Script
（mission.ts、gate.ts、detections.ts）把它們拆成欄位，
輸出 /studio_script/mission、/studio_script/gate、/studio_script/detections。
"""
import json
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / 'orca_mission_v2.json'
OUT_POOLSIDE = HERE / 'orca_sim_poolside.json'

MISSION = '/studio_script/mission'
GATE = '/studio_script/gate'
DET = '/studio_script/detections'

# 模型的類別（ml/rfdetr/config/training_config.json 的 class_names）與 Plot 的顏色
CLASSES = [
    ('gate', '#4e9a06'),
    ('qualification_gate', '#8ae234'),
    ('orange_flare', '#f57900'),
    ('red_flare', '#cc0000'),
    ('yellow_flare', '#c4a000'),
    ('blue_flare', '#3465a4'),
    ('red_drum', '#ef2929'),
    ('blue_drum', '#729fcf'),
]


def image(topic):
    return {'imageMode': {'imageTopic': topic}, 'followMode': 'follow-pose', 'scene': {}, 'transforms': {},
            'topics': {}, 'layers': {}, 'synchronize': False}


def plot(*paths, legend='floating', y=None):
    cfg = {'paths': [{'value': v, 'enabled': True, 'timestampMethod': 'receiveTime', 'label': label, 'color': color}
                     for v, label, color in paths],
           'showXAxisLabels': True, 'showYAxisLabels': True, 'showLegend': True, 'legendDisplay': legend,
           'isSynced': True, 'xAxisVal': 'timestamp'}
    if y is not None:
        cfg['minYValue'], cfg['maxYValue'] = y
    return cfg


def live(cfg, seconds=30):
    """即時看的曲線：x 軸跟著最新的資料，只顯示最近幾秒"""
    return {**cfg, 'followingViewWidth': seconds}


def indicator(path, fallback, *rules):
    """燈號：rules 是 (運算子, 值, 顏色, 文字)，都不符合時顯示 fallback（顏色, 文字）"""
    return {'path': path, 'style': 'background', 'fallbackColor': fallback[0], 'fallbackLabel': fallback[1],
            'rules': [{'operator': op, 'rawValue': v, 'color': c, 'label': label} for op, v, c, label in rules]}


RED, GREEN, ORANGE, BLUE, GRAY = '#cc0000', '#4e9a06', '#f57900', '#3465a4', '#555753'


def states(*paths):
    return {'paths': [{'value': v, 'timestampMethod': 'receiveTime', 'label': label} for v, label in paths],
            'isSynced': True}


def split(first, second, direction, percent):
    return {'first': first, 'second': second, 'direction': direction, 'splitPercentage': percent}


config = {
    # ---------- 即時 ----------
    'Image!live_front': image('/detections/image/compressed'),
    'Indicator!kill': indicator('/kill_switch.data', (GRAY, 'kill switch：沒資料'),
                                ('=', 'true', RED, 'KILL（磁鐵不在）'), ('=', 'false', GREEN, '磁鐵在：可運行')),
    'Indicator!connected': indicator('/mavros/state.connected', (GRAY, '飛控：沒資料'),
                                     ('=', 'true', GREEN, '飛控已連線'), ('=', 'false', RED, '飛控斷線')),
    'Indicator!armed': indicator('/mavros/state.armed', (GRAY, '解鎖：沒資料'),
                                 ('=', 'true', ORANGE, '已解鎖'), ('=', 'false', GREEN, '上鎖')),
    'Indicator!mode': indicator('/mavros/state.mode', (GRAY, '模式：沒資料'),
                                ('=', 'MANUAL', GRAY, 'MANUAL'), ('=', 'STABILIZE', BLUE, 'STABILIZE'),
                                ('=', 'ALT_HOLD', GREEN, 'DEPTH_HOLD（ALT_HOLD）')),
    'StateTransitions!live': states(
        ('/kill_switch.data', 'kill（true = 磁鐵不在）'),
        ('/mavros/state.armed', '解鎖'),
        ('/mavros/state.mode', '飛控模式'),
        (f'{MISSION}.node', '行為樹節點（跑任務時）'),
    ),
    'Plot!live_depth': live(plot(
        ('/mavros/global_position/rel_alt.data.@negative', '深度 [m]，往下 +（零點是飛控開機時，不是 zero）', '#3465a4'),
        (f'{MISSION}.depth', '任務的深度 [m]（zero 之後）', '#729fcf'),
        ('/auv_control.target_depth', '目標深度 [m]（zero 之後）', '#ef2929'),
    )),
    'Plot!live_attitude': live(plot(
        ('/mavros/imu/euler.vector.x.@degrees', 'roll [deg]（右側往下 +）', '#4e9a06'),
        ('/mavros/imu/euler.vector.y.@degrees', 'pitch [deg]', '#c4a000'),
    )),
    'Plot!live_heading': live(plot(
        ('/mavros/global_position/compass_hdg.data', '羅盤航向 [deg]（0 = 北，順時針）', '#3465a4'),
        (f'{MISSION}.heading', '任務的航向 [deg]（zero 之後）', '#729fcf'),
    )),
    'Plot!live_manual': live(plot(
        ('/mavros/manual_control/send.x', 'x 前後', '#75507b'),
        ('/mavros/manual_control/send.y', 'y 左右', '#f57900'),
        ('/mavros/manual_control/send.z', 'z 升降（500 = 不動）', '#3465a4'),
        ('/mavros/manual_control/send.r', 'r 轉向', '#4e9a06'),
    )),
    'Plot!live_pwm': live(plot(*(
        (f'/mavros/rc/out.channels[{i}]', f'推進器 {i + 1}', c)
        for i, c in enumerate(['#cc0000', '#f57900', '#c4a000', '#4e9a06',
                               '#06989a', '#3465a4', '#75507b', '#555753'])))),
    'Plot!live_battery': live(plot(
        ('/mavros/battery.voltage', '電壓 [V]', '#cc0000'),
        ('/mavros/battery.current', '電流 [A]', '#3465a4'),
    ), seconds=120),
    'RosOut!live_log': {'searchTerms': [], 'minLogLevel': 2, 'topicToRender': '/rosout'},

    # ---------- 過門 ----------
    'Image!front': image('/detections/image/compressed'),
    'Image!bottom': image('/detections/bottom_image/compressed'),
    'StateTransitions!mission': states(
        (f'{MISSION}.node', '行為樹節點'),
        (f'{MISSION}.fc_mode', '飛控模式'),
        (f'{MISSION}.armed', '解鎖'),
        (f'{GATE}.seen', '前視看到門'),
    ),
    # 前視每個類別的水平偏移（中央 0、右緣 +1），加上底部相機分數最高那個的 x、y
    'Plot!offset': plot(
        *[(f'{DET}.front.{c}.offset_x', f'前視 {c}', color) for c, color in CLASSES],
        (f'{DET}.bottom.best.offset_x', '底部最高分 x（右 +）', '#75507b'),
        (f'{DET}.bottom.best.offset_y', '底部最高分 y（下 +）', '#ad7fa8'),
        legend='left', y=(-1, 1),
    ),
    # 每個類別在兩台相機裡的最高分；沒看到時斷線
    'Plot!detect': plot(
        *[(f'{DET}.score.{c}', c, color) for c, color in CLASSES],
        legend='left', y=(0, 1),
    ),
    'Plot!depth': plot(
        (f'{MISSION}.depth', '深度 [m]（歸零後，2 Hz）', '#3465a4'),
        ('/auv_control.target_depth', '目標深度 [m]', '#ef2929'),
    ),
    'Plot!thrust': plot(
        ('/auv_control.surge', 'surge（前 +）', '#75507b'),
        ('/auv_control.sway', 'sway（右 +）', '#f57900'),
    ),
    'Plot!heading': plot(
        (f'{MISSION}.heading', '航向 [deg]（歸零後，2 Hz）', '#3465a4'),
        ('/auv_control.target_yaw', '目標航向 [deg]', '#ef2929'),
    ),
    'RawMessages!mission': {'topicPath': MISSION, 'fontSize': 12, 'defaultExpanded': True},
    'RawMessages!mavros_state': {'topicPath': '/mavros/state', 'fontSize': 12, 'defaultExpanded': True},
    'RosOut!log': {'searchTerms': [], 'minLogLevel': 1, 'topicToRender': '/rosout'},
    'Tab!orca_mission': {
        'activeTabIdx': 0,
        'tabs': [
            {'title': '即時',
             'layout': split(
                 split('Image!live_front',
                       split(split(split('Indicator!kill', 'Indicator!connected', 'row', 50),
                                   split('Indicator!armed', 'Indicator!mode', 'row', 50), 'row', 50),
                             'StateTransitions!live', 'column', 22),
                       'column', 55),
                 split(split(split('Plot!live_depth', 'Plot!live_attitude', 'row', 50),
                             split(split('Plot!live_heading', 'Plot!live_manual', 'row', 50),
                                   split('Plot!live_pwm', 'Plot!live_battery', 'row', 50), 'column', 50),
                             'column', 34),
                       'RosOut!live_log', 'column', 72),
                 'row', 45)},
            {'title': '過門',
             'layout': split(
                 split('Image!front', 'Image!bottom', 'column', 62),
                 split('StateTransitions!mission',
                       split('Plot!offset', split('Plot!detect', 'Plot!thrust', 'column', 50), 'column', 34),
                       'column', 28),
                 'row', 50)},
            {'title': '飛控、log',
             'layout': split(
                 split(split('Plot!heading', 'Plot!depth', 'column', 50), 'RawMessages!mission', 'column', 60),
                 split('RawMessages!mavros_state', 'RosOut!log', 'column', 35),
                 'row', 50)},
        ],
    },
}

# ---------- 模擬：池邊視角 ----------
poolside = {
    'Image!poolside': image('/poolside_camera/image/compressed'),
    **{k: config[k] for k in ('Image!front', 'Image!bottom', 'StateTransitions!mission', 'Plot!depth')},
}
poolside_layout = split(
    split('Image!poolside', split('StateTransitions!mission', 'Plot!depth', 'row', 60), 'column', 70),
    split('Image!front', 'Image!bottom', 'column', 50),
    'row', 68)


def layout(panels, root):
    return {
        'configById': panels,
        'globalVariables': {},
        'userNodes': USER_NODES,
        'playbackConfig': {'speed': 1},
        'layout': root,
    }


USER_NODES = {
    'orca-mission-status': {'name': 'mission（/mission/status → 欄位）',
                            'sourceCode': (HERE / 'mission.ts').read_text()},
    'orca-gate': {'name': 'gate（/detections → 有沒有看到門）',
                  'sourceCode': (HERE / 'gate.ts').read_text()},
    'orca-detections': {'name': 'detections（/detections → 各類別的偏移、分數）',
                        'sourceCode': (HERE / 'detections.ts').read_text()},
}

for out, panels, root in ((OUT, config, 'Tab!orca_mission'), (OUT_POOLSIDE, poolside, poolside_layout)):
    out.write_text(json.dumps(layout(panels, root), ensure_ascii=False, indent=2) + '\n')
    print(f'寫入 {out}')
