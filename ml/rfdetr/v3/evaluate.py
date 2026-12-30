"""算每一類的 AP，跟舊模型 v2 比（同一份修正過的標籤）。

  python evaluate.py                                      runs/full/checkpoint_best_total.pth
  python evaluate.py --weights 某個.pth --sets test       只跑一組
  python evaluate.py --limit 100                          只抽 100 張，看看能不能跑

三組資料：valid（1,648 張）、test（1,754 張）、testnored（test 去掉紅色，模擬我們的相機在水下幾乎沒有紅色）。
偵測結果存在權重旁邊的 eval/，中途停掉再跑會接著做。
"""
import argparse, contextlib, io, json, random
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--weights", type=Path, default=HERE / "runs" / "full" / "checkpoint_best_total.pth")
    a.add_argument("--data", type=Path, default=HERE / "data")
    a.add_argument("--sets", nargs="+", default=["valid", "test", "testnored"], choices=["valid", "test", "testnored"])
    a.add_argument("--limit", type=int)
    a = a.parse_args()
    from pycocotools.coco import COCO
    from pycocotools.cocoeval import COCOeval
    from rfdetr import RFDETRLarge

    v2 = json.loads((HERE / "baseline_v2.json").read_text(encoding="utf-8"))
    model = RFDETRLarge(pretrain_weights=str(a.weights), num_classes=8)
    names = model.class_names
    for s in a.sets:
        with contextlib.redirect_stdout(io.StringIO()):
            gt = COCO(str(a.data / "lists" / f"{'valid' if s == 'valid' else 'test'}.json"))
        cat = {c["name"]: c["id"] for c in gt.dataset["categories"] if c["id"]}
        imgs = gt.dataset["images"]
        if a.limit:
            imgs = random.Random(0).sample(imgs, min(a.limit, len(imgs)))
        out = a.weights.parent / "eval" / f"{a.weights.stem}_{s}.jsonl"
        out.parent.mkdir(exist_ok=True)
        stamp = {"weights_mtime": a.weights.stat().st_mtime}
        lines = out.read_text(encoding="utf-8").splitlines() if out.exists() else []
        if not lines or json.loads(lines[0]) != stamp:                  # 權重換過就重算
            out.write_text(json.dumps(stamp) + "\n", encoding="utf-8")
            lines = lines[:0]
        det = {(r := json.loads(x))["f"]: r["d"] for x in lines[1:]}
        with open(out, "a", encoding="utf-8") as h:
            for n, i in enumerate(imgs):
                f = i["file_name"]
                if f in det:
                    continue
                x = np.array(Image.open(a.data / "pool" / f).convert("RGB"))
                if s == "testnored":
                    x[..., 0] = np.clip(x[..., 0].astype(int) - (0.9 * x[..., 1]).astype(int), 0, 255)
                r = model.predict(Image.fromarray(x), threshold=0.02)
                det[f] = [[names[c], round(float(q), 4), [round(float(v), 1) for v in b]] for c, q, b in zip(r.class_id, r.confidence, r.xyxy) if c < len(names)]
                h.write(json.dumps(dict(f=f, d=det[f])) + "\n")
                if n % 50 == 0:
                    print(f"\r{s} {n}/{len(imgs)}", end="", flush=True)
        ids = {i["id"]: i["file_name"] for i in imgs}
        res = [dict(image_id=k, category_id=cat[c], bbox=[b[0], b[1], b[2] - b[0], b[3] - b[1]], score=q) for k, f in ids.items() for c, q, b in det[f] if c in cat]
        rows = {}
        with contextlib.redirect_stdout(io.StringIO()):
            dt = gt.loadRes(res)
            for c, k in cat.items():
                e = COCOeval(gt, dt, "bbox")
                e.params.catIds, e.params.imgIds = [k], list(ids)
                e.evaluate(), e.accumulate(), e.summarize()
                rows[c] = (100 * e.stats[0], 100 * e.stats[1])
        rows["mean"] = tuple(np.mean(list(rows.values()), 0))
        print(f"\r{s}" + (f"（只抽 {len(imgs)} 張，不能拿來跟 v2 比）" if a.limit else "") + " " * 20)
        print(f"  {'':20}{'AP50:95':>9}{'v2':>7}{'AP50':>9}{'v2':>7}")
        for c, (p, q) in rows.items():
            o = v2[s][c]
            print(f"  {c:20}{p:9.1f}{o[0]:7.1f}{q:9.1f}{o[1]:7.1f}" + ("   ← AP50 比 v2 差" if q < o[1] - 0.1 and not a.limit else ""))


if __name__ == "__main__":
    main()
