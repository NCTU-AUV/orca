"""把訓練過程畫成 runs/full/progress.png：進度、loss、AP、每一類的 AP。

  python plot.py            畫一次
  python plot.py --watch    每 3 分鐘重畫，Ctrl-C 停止
loss 和 AP 每跑完一輪才有新的點，中間只有進度條會動。
"""
import argparse, csv, json, time
from datetime import datetime, timedelta
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
INK, INK2, GRID, BLUE, ORANGE, TRACK = "#191919", "#666666", "#e4e4e4", "#257de0", "#f47230", "#ececec"
plt.rcParams.update({"font.size": 13, "text.color": INK, "axes.edgecolor": GRID, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False})


def read(run):
    ep, step = {}, -1
    for p in sorted(run.glob("metrics_before*.csv")) + [run / "metrics.csv"]:
        if not p.exists():
            continue
        for x in csv.DictReader(open(p, encoding="utf-8")):
            if x.get("step"):
                step = int(float(x["step"])) if p.name == "metrics.csv" else max(step, int(float(x["step"])))
            for k, v in x.items():
                if k and v and ("val/" in k or k.startswith("train/loss")):
                    ep.setdefault(int(x["epoch"]) + 1, {})[k] = float(v)
    return ep, step + 1


def draw(run, epochs, seen):
    ep, s = read(run)
    spe = 1978                                      # 31,633 筆 ÷ 16
    seen.append((time.time(), s))
    first = next((h for h in seen if h[1] < s), None)
    eta = ""
    if s >= epochs * spe:
        eta = ", finished"
    elif first and seen[-1][0] - first[0] > 900:
        v = (s - first[1]) / (seen[-1][0] - first[0])
        eta = ", done about " + (datetime.now() + timedelta(seconds=(epochs * spe - s) / v)).strftime("%m-%d %H:%M")
    f = plt.figure(figsize=(9, 14.4), facecolor="white")
    f.text(.06, .968, "SAUVC detector v3, full training", fontsize=21, weight="bold")
    f.text(.06, .948, f"Picture from {datetime.now():%Y-%m-%d %H:%M}. Loss and AP get a new point after every epoch.", fontsize=11.5, color=INK2)
    p = f.add_axes([.06, .872, .88, .056])
    p.axis("off"), p.set_xlim(0, epochs), p.set_ylim(0, 1)
    for i in range(epochs):
        p.barh(.22, .92, height=.36, left=i + .04, color=TRACK)
        p.barh(.22, .92 * min(max(s / spe - i, 0), 1), height=.36, left=i + .04, color=BLUE)
    p.text(.04, .68, f"Epoch {min(s // spe + 1, epochs)} of {epochs}", fontsize=16, weight="bold")
    p.text(epochs - .04, .68, f"{100 * s / spe / epochs:.0f} % of all steps{eta}", ha="right", color=INK2)

    def axes(y, title, sub):
        x = f.add_axes([.09, y, .80, .155])
        x.set_xlim(.6, epochs + .4), x.set_xticks(range(1, epochs + 1)), x.grid(axis="y", color=GRID, lw=1), x.set_axisbelow(True), x.tick_params(length=0)
        x.set_title(title, loc="left", fontsize=15, weight="bold", pad=24, x=-.035)
        x.text(-.035, 1.03, sub, transform=x.transAxes, fontsize=11, color=INK2)
        return x

    def line(x, key, color, name, m=1, fmt="{:.1f}"):
        q = [(e, m * r[key]) for e, r in sorted(ep.items()) if key in r]
        if q:
            x.plot(*zip(*q), color=color, lw=2, marker="o", ms=8, mec="white", mew=2)
            x.annotate(f"{name} {fmt.format(q[-1][1])}".strip(), q[-1], xytext=(9, 0), textcoords="offset points", va="center", fontsize=11.5)
        return [v for _, v in q]

    x = axes(.655, "Training loss (lower is better)", "Mean of the epoch. The learning rate drops at epoch 13.")
    y = line(x, "train/loss", BLUE, "", fmt="{:.2f}")
    x.set_ylim(max(0, min(y) - .4), max(y) + .4) if y else x.set_ylim(0, 5)
    x = axes(.425, "AP on the validation pictures (higher is better)", "Mean of the 8 classes. AP 50 = box roughly right, AP 50:95 = box also tight.")
    y = line(x, "val/ema_mAP_50", ORANGE, "AP 50", 100) + line(x, "val/ema_mAP_50_95", BLUE, "AP 50:95", 100)
    x.set_ylim(min(y + [70]) - 5, 101), x.set_xlabel("Epoch", color=INK2, fontsize=11.5)
    v2 = json.loads((HERE / "baseline_v2.json").read_text(encoding="utf-8"))["valid"]
    x = f.add_axes([.27, .045, .66, .30])
    last = max((e for e, r in ep.items() if "val/ema_mAP_50" in r), default=None)
    x.set_title("AP 50:95 of each class", loc="left", fontsize=15, weight="bold", pad=24, x=-.318)
    x.text(-.318, 1.02, f"Bar: epoch {last or '-'}. Black mark: old model v2.", transform=x.transAxes, fontsize=11, color=INK2)
    cls = [c for c in v2 if c != "mean"]
    for i, c in enumerate(cls):
        if last:
            w = 100 * ep[last].get("val/ema_AP/" + c, 0)
            x.barh(-i, w, height=.46, color=BLUE, zorder=2), x.text(w + 1, -i, f"{w:.0f}", va="center", fontsize=12.5)
        for k, lw in (("white", 5.5), (INK, 2.5)):
            x.plot([v2[c][0]] * 2, [-i - .34, -i + .34], color=k, lw=lw, solid_capstyle="butt", zorder=4)
    x.set_yticks([-i for i in range(len(cls))], [c.replace("_", " ") for c in cls], color=INK, fontsize=12.5)
    x.set_xlim(0, 106), x.grid(axis="x", color=GRID, lw=1), x.set_axisbelow(True), x.tick_params(length=0), x.spines["bottom"].set_visible(False)
    f.savefig(run / "progress.png", dpi=110)
    plt.close(f)
    print(f"{datetime.now():%H:%M} step {s:,} / {epochs * spe:,}{eta}  {run / 'progress.png'}", flush=True)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--run", type=Path, default=HERE / "runs" / "full")
    a.add_argument("--epochs", type=int, default=15)
    a.add_argument("--watch", action="store_true")
    a = a.parse_args()
    seen = []
    while True:
        try:
            draw(a.run, a.epochs, seen)
        except (OSError, ValueError, KeyError) as e:        # 檔案正在寫，下一次再畫
            print("這次沒畫成：", e)
        if not a.watch:
            break
        time.sleep(180)


if __name__ == "__main__":
    main()
