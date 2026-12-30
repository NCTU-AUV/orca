"""下載 v3 的訓練資料和存檔（GitHub Release，約 2.8 GB），檢查 sha256，解開到 data/ 和 runs/full/。只用標準函式庫。

  python get_data.py                 全部
  python get_data.py --no-checkpoint 只要資料（從頭訓練，或只跑 evaluate.py）
  python get_data.py --from 資料夾   檔案已經在本機（隨身碟、區網）時不用下載
中途斷掉就再跑一次，下載好的檔案不會重抓。
"""
import argparse, hashlib, http.client, json, shutil, sys, tarfile, time, urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        while b := f.read(1 << 22):
            h.update(b)
    return h.hexdigest()


def fetch(url, out, size):
    part = out.with_name(out.name + ".part")
    for attempt in range(20):
        have = part.stat().st_size if part.exists() else 0
        if have >= size:
            break
        try:
            q = urllib.request.Request(url, headers={"Range": f"bytes={have}-"} if have else {})
            with urllib.request.urlopen(q, timeout=60) as r, open(part, "ab" if r.status == 206 else "wb") as f:
                n = have if r.status == 206 else 0
                while b := r.read(1 << 20):
                    f.write(b)
                    n += len(b)
                    print(f"\r  {out.name}  {n / 1e6:.0f} / {size / 1e6:.0f} MB", end="", flush=True)
            print()
        except (OSError, http.client.HTTPException) as e:
            print(f"\n  連線中斷（{e}），10 秒後接著下載")
            time.sleep(10)
    if not part.exists() or part.stat().st_size < size:
        sys.exit(f"{out.name} 沒有下載完，請再跑一次（會接著下載）")
    part.replace(out)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--from", dest="src", type=Path, help="已經下載好的資料夾")
    a.add_argument("--no-checkpoint", action="store_true")
    a.add_argument("--data", type=Path, default=HERE / "data")
    a.add_argument("--run", type=Path, default=HERE / "runs" / "full")
    a = a.parse_args()
    m = json.loads((HERE / "assets.json").read_text(encoding="utf-8"))
    dl, pool, lists = a.data / "download", a.data / "pool", a.data / "lists"
    for d in (dl, pool, lists):
        d.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(a.data).free < 7e9:
        sys.exit("磁碟空間不夠：下載和解開需要約 7 GB，訓練再多約 9 GB")
    for f in m["files"]:
        if a.no_checkpoint and f["kind"] == "checkpoint":
            continue
        done = dl / (f["name"] + ".ok")
        if done.exists() and done.read_text() == f["sha256"]:
            print("已經有了：", f["name"])
            continue
        p = (a.src or dl) / f["name"]
        if not p.exists():
            if a.src:
                sys.exit(f"{a.src} 裡沒有 {f['name']}")
            fetch(m["url"] + f["name"], p, f["size"])
        if sha256(p) != f["sha256"]:
            if not a.src:
                p.unlink()
            sys.exit(f"{f['name']} 內容不對（sha256 不符），請再跑一次")
        if f["kind"] == "checkpoint":
            a.run.mkdir(parents=True, exist_ok=True)
            out = a.run / f["as"]
            if out.exists():
                print("  保留現有的", out)
            else:
                shutil.copyfile(p, out)
        else:
            with tarfile.open(p) as t:
                t.extractall(pool if f["kind"] == "images" else lists, filter="data")
        done.write_text(f["sha256"])
        if not a.src:
            p.unlink()          # 解開後就不用留
        print("好了：", f["name"])
    n = sum(1 for _ in pool.iterdir())
    need = {i["file_name"] for s in ("train_6000", "valid", "test") for i in json.loads((lists / f"{s}.json").read_text(encoding="utf-8"))["images"]}
    miss = [x for x in need if not (pool / x).exists()]
    print(f"影像 {n:,} 張，清單需要 {len(need):,} 張，缺 {len(miss)} 張")
    sys.exit(1 if miss else 0)


if __name__ == "__main__":
    main()
