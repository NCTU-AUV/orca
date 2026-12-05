#!/usr/bin/env python3
"""產生 Foxglove layout：orca_mission_v2.json（看 deploy/sim/mission.sh 錄的 rosbag）。

    python3 tools/foxglove/make_layout.py      # 改了這個檔或 *.ts 之後重新產生

Foxglove：右上角 layout 選單 → Import from file… → 選 tools/foxglove/orca_mission_v2.json，
再開 deploy/sim/logs/bag/<樹>_<時間>/ 裡的 .mcap。

兩個分頁：
- 過門：前視、底部畫好框的影像，行為樹節點／飛控模式／解鎖／有沒有看到門，
  各類別辨識物的偏移、各類別的辨識分數、推力
- 飛控、log：航向、深度、/studio_script/mission 整筆、/mavros/state、/rosout

/mission/status 是 JSON 字串，/detections 是陣列，Plot 都不能直接用，所以 layout 裡帶三個 User Script
（mission.ts、gate.ts、detections.ts）把它們拆成欄位，
輸出 /studio_script/mission、/studio_script/gate、/studio_script/detections。
"""
import json
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / 'orca_mission_v2.json'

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


def states(*paths):
    return {'paths': [{'value': v, 'timestampMethod': 'receiveTime', 'label': label} for v, label in paths],
            'isSynced': True}


def split(first, second, direction, percent):
    return {'first': first, 'second': second, 'direction': direction, 'splitPercentage': percent}


config = {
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

layout = {
    'configById': config,
    'globalVariables': {},
    'userNodes': {
        'orca-mission-status': {'name': 'mission（/mission/status → 欄位）',
                                'sourceCode': (HERE / 'mission.ts').read_text()},
        'orca-gate': {'name': 'gate（/detections → 有沒有看到門）',
                      'sourceCode': (HERE / 'gate.ts').read_text()},
        'orca-detections': {'name': 'detections（/detections → 各類別的偏移、分數）',
                            'sourceCode': (HERE / 'detections.ts').read_text()},
    },
    'playbackConfig': {'speed': 1},
    'layout': 'Tab!orca_mission',
}

OUT.write_text(json.dumps(layout, ensure_ascii=False, indent=2) + '\n')
print(f'寫入 {OUT}')
