"""下載底部相機桶子模型的圖和模型（GitHub Release，約 590 MB），檢查 sha256，整理成可以直接訓練的樣子。只用標準函式庫。

  python get_data.py               全部
  python get_data.py --from 資料夾 檔案已經在本機時不用下載
中途斷掉就再跑一次，下載好的檔案不會重抓。結果都在 data/：
  coco/       訓練 6,825 張、驗證 310 張（COCO 格式）    coco_mini/  給 test_unclip.py 用的 22 張
  renders/    原始的合成圖和標註                         val.json    固定的合成驗證題（190 張）
  real_own/   我們自己的 160 張真照片和答案（own.json）  *.pth       起點 v2small、第一個模型 v2_40
"""
import argparse
import hashlib
import http.client
import json
import shutil
import subprocess
import sys
import tarfile
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
SKIP = 'r_0100077,r_0120110,r_0100282'      # 兩張隔著桶壁看到桶底、一張露出沒標的球邊


def sha256(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        while b := f.read(1 << 22):
            h.update(b)
    return h.hexdigest()


def fetch(url, out, size):
    part = out.with_name(out.name + '.part')
    for _ in range(20):
        have = part.stat().st_size if part.exists() else 0
        if have >= size:
            break
        try:
            q = urllib.request.Request(url, headers={'Range': f'bytes={have}-'} if have else {})
            with urllib.request.urlopen(q, timeout=60) as r, open(part, 'ab' if r.status == 206 else 'wb') as f:
                n = have if r.status == 206 else 0
                while b := r.read(1 << 20):
                    f.write(b)
                    n += len(b)
                    print(f'\r  {out.name}  {n / 1e6:.0f} / {size / 1e6:.0f} MB', end='', flush=True)
            print()
        except (OSError, http.client.HTTPException) as e:
            print(f'\n  連線中斷（{e}），10 秒後接著下載')
            time.sleep(10)
    if not part.exists() or part.stat().st_size < size:
        sys.exit(f'{out.name} 沒有下載完，請再跑一次（會接著下載）')
    part.replace(out)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--from', dest='src', type=Path, help='已經下載好的資料夾')
    a = a.parse_args()
    m, data = json.loads((HERE / 'assets.json').read_text(encoding='utf-8')), HERE / 'data'
    data.mkdir(exist_ok=True)
    if shutil.disk_usage(data).free < 3e9:
        sys.exit('磁碟空間不夠：下載和整理需要約 2 GB')
    for f in m['files']:
        p, done = data / f['name'], data / (f['name'] + '.ok')
        if done.exists() and done.read_text() == f['sha256']:
            print('已經有了：', f['name'])
            continue
        if a.src:
            shutil.copyfile(a.src / f['name'], p)
        else:
            fetch(m['url'] + f['name'], p, f['size'])
        if sha256(p) != f['sha256']:
            p.unlink()
            sys.exit(f"{f['name']} 內容不對（sha256 不符），請再跑一次")
        if p.suffix == '.tar':
            with tarfile.open(p) as t:
                t.extractall(data, filter='data')
            p.unlink()
        done.write_text(f['sha256'])
        print('好了：', f['name'])
    R, py = 'renders/', lambda *c: subprocess.run([sys.executable, *c], cwd=data, check=True)
    for out, train, valid in (('coco', 'trial/train trial/val b2/redo b2/train b3/train', 'b2/val b3/val'), ('coco_mini', 'mini', 'b2/val')):
        if not (data / out / 'valid' / '_annotations.coco.json').exists():
            shutil.rmtree(data / out, ignore_errors=True)               # 上次做到一半的
            py(HERE / 'train/make_coco.py', out, *(f"{s}={','.join(R + v for v in d.split())}" for s, d in (('train', train), ('valid', valid))), f'skip={SKIP}')
    py(HERE / 'train/truth_from_render.py', R + 'b2/val', 'val.json')
    n = {s: len(json.loads((data / 'coco' / s / '_annotations.coco.json').read_text())['images']) for s in ('train', 'valid')}
    print('訓練', n['train'], '張，驗證', n['valid'], '張')
    sys.exit(0 if n == dict(train=6825, valid=310) else '張數不對')


if __name__ == '__main__':
    main()
