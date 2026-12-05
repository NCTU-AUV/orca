#!/usr/bin/env python3
"""把 Blue Robotics 公開的 T200 性能表（xlsx）轉成 t200_performance.csv，給 thruster_est.py 查表用。

    python3 t200_table.py <T200-Public-Performance-Data-10-20V-September-2019.xlsx>

- 來源：https://cad.bluerobotics.com/T200-Public-Performance-Data-10-20V-September-2019.xlsx
  （2019-09-24，約 99 KB）。xlsx 不進 repo，只收轉出來的 CSV；表沒改版就不用重跑。
- 每個電壓（10、12、14、16、18、20 V）一張工作表，PWM 1100～1900 µs 每 4 µs 一列：
  轉速（RPM，不分正反轉）、電流（A）、推力（kgf，反轉為負）。這是繫留（固定不動）、穩態時量的。
- 輸出 t200_performance.csv（跟這支程式同一個資料夾）：voltage_v、pwm_us、rpm、current_a、force_n，
  推力換成 N（× 9.80665），轉速照推力的方向加上正負號（反轉為負）。
- 只用標準函式庫讀 xlsx（xlsx 是 zip 包 XML），不用裝 openpyxl。
- 會順便跟 sim/models/orca/t200_bollard.csv（同一份表的推力欄，模擬用的）比對，對不上就報錯。
"""
import csv
import os
import re
import sys
import xml.etree.ElementTree as ET
import zipfile

KGF = 9.80665
NS = {'m': 'http://schemas.openxmlformats.org/spreadsheetml/2006/main',
      'r': 'http://schemas.openxmlformats.org/officeDocument/2006/relationships'}
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 't200_performance.csv')
BOLLARD = os.path.join(HERE, '..', '..', 'sim', 'models', 'orca', 't200_bollard.csv')
# 工作表的欄位標題（前後有空白）→ 輸出的欄位
COLS = {'PWM (µs)': 'pwm', 'RPM': 'rpm', 'Current (A)': 'current', 'Force (Kg f)': 'force'}


def read_sheets(path):
    """回傳 {工作表名稱: [{欄位標題: 值字串}]}。"""
    with zipfile.ZipFile(path) as z:
        def xml(name):
            return ET.fromstring(z.read(name))
        shared = [''.join(t.text or '' for t in si.iter('{%s}t' % NS['m']))
                  for si in xml('xl/sharedStrings.xml').findall('m:si', NS)]
        rels = {r.get('Id'): r.get('Target') for r in xml('xl/_rels/workbook.xml.rels')}
        sheets = {}
        for sh in xml('xl/workbook.xml').iter('{%s}sheet' % NS['m']):
            target = rels[sh.get('{%s}id' % NS['r'])].lstrip('/')
            root = xml(target if target.startswith('xl/') else 'xl/' + target)
            rows = []
            for row in root.iter('{%s}row' % NS['m']):
                cells = {}
                for c in row.findall('m:c', NS):
                    v = c.find('m:v', NS)
                    if v is not None:
                        col = re.match(r'[A-Z]+', c.get('r')).group()
                        cells[col] = shared[int(v.text)] if c.get('t') == 's' else v.text
                rows.append(cells)
            sheets[sh.get('name')] = rows
    return sheets


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = []
    for name, rows in read_sheets(sys.argv[1]).items():
        m = re.fullmatch(r'\s*(\d+)\s*V\s*', name)
        if not m or not rows:
            continue                                  # 「READ ME FIRST」
        volt = int(m.group(1))
        header = {col: COLS[t.strip()] for col, t in rows[0].items() if t.strip() in COLS}
        if sorted(header.values()) != sorted(COLS.values()):
            sys.exit(f'{name}：欄位標題對不上（{rows[0]}）')
        for cells in rows[1:]:
            r = {key: float(cells[col]) for col, key in header.items() if col in cells}
            if len(r) != len(COLS):
                continue
            force = r['force'] * KGF
            rpm = -r['rpm'] if force < 0 else r['rpm']
            out.append((volt, int(round(r['pwm'])), rpm, r['current'], force))
    out.sort()
    volts = sorted({v for v, *_ in out})
    pwms = {v: [p for vv, p, *_ in out if vv == v] for v in volts}
    if len(volts) < 2 or any(pwms[v] != pwms[volts[0]] for v in volts):
        sys.exit(f'每個電壓的 PWM 格點要一樣（電壓 {volts}）')

    # 跟模擬用的推力表比對（同一份資料，那份只有推力）
    with open(BOLLARD, newline='') as f:
        bollard = list(csv.DictReader(line for line in f if not line.startswith('#')))
    force = {(v, p): fn for v, p, _, _, fn in out}
    worst = max(abs(force[(v, int(row['pwm']))] - float(row[f'{v}V'])) for row in bollard for v in volts)
    if worst > 1e-3:
        sys.exit(f'推力欄跟 {BOLLARD} 差了 {worst:.4f} N，表可能改版了')

    with open(OUT, 'w', newline='') as f:
        f.write('# Blue Robotics T200 性能表（繫留、穩態），來源 https://cad.bluerobotics.com/'
                'T200-Public-Performance-Data-10-20V-September-2019.xlsx，由 tools/fc_logs/t200_table.py 轉出。'
                'rpm、force_n 反轉為負；current_a 不分方向\n')
        w = csv.writer(f)
        w.writerow(['voltage_v', 'pwm_us', 'rpm', 'current_a', 'force_n'])
        for v, p, rpm, cur, fn in out:
            w.writerow([v, p, f'{rpm:.1f}', f'{cur:.3f}', f'{fn:.4f}'])
    print(f'{OUT}：{len(volts)} 個電壓 {volts} V × {len(pwms[volts[0]])} 個 PWM；'
          f'推力跟 t200_bollard.csv 一致（最大差 {worst:.1e} N）')


if __name__ == '__main__':
    sys.exit(main())
