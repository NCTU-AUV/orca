"""訓練 v3。設定跟 Colab 上那次一樣；runs/full/ 裡有存檔就從最新的一輪接著跑，沒有就從頭開始。

  python train.py                 接著跑到第 15 輪
  python train.py --smoke         兩三分鐘的小測試，確認環境能跑（寫到 runs/smoke，不動正式的存檔）
  python train.py --batch 4       顯示記憶體不夠或太多時自己指定（1、2、4、8、16；等效 batch 固定是 16）
"""
import argparse, json, os, random, re, shutil, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
AUG = {
    "HorizontalFlip": {"p": 0.5},
    "RandomBrightnessContrast": {"brightness_limit": 0.2, "contrast_limit": 0.2, "p": 0.5},
    "MultiplicativeNoise": {"multiplier": (0.9, 1.1), "per_channel": True, "elementwise": False, "p": 0.5},
    "GaussianBlur": {"blur_limit": (3, 5), "p": 0.15},
    "GaussNoise": {"std_range": (0.01, 0.04), "p": 0.15},
}


def newest(run):
    c = sorted(run.glob("checkpoint_*[0-9].ckpt"), key=lambda p: int(re.findall(r"\d+", p.name)[-1]))
    return c[-1] if c else None


def dataset(data, out, name, smoke):
    """RF-DETR 要的 train/ valid/ test/ 三個資料夾；影像不複製，清單裡寫絕對路徑。"""
    for split, src in (("train", name), ("valid", "valid"), ("test", "test")):
        d = json.loads((data / "lists" / f"{src}.json").read_text(encoding="utf-8"))
        if smoke:
            d["images"] = random.Random(0).sample(d["images"], 160 if split == "train" else 24)
            keep = {i["id"] for i in d["images"]}
            d["annotations"] = [x for x in d["annotations"] if x["image_id"] in keep]
        for i in d["images"]:
            p = data / "pool" / i["file_name"]
            if not p.exists():
                sys.exit(f"缺少影像 {p}，請先跑 python get_data.py")
            i["file_name"] = p.as_posix()
        (out / split).mkdir(parents=True, exist_ok=True)
        (out / split / "_annotations.coco.json").write_text(json.dumps(d), encoding="utf-8")
        print(f"{split}: {len(d['images']):,} 筆，{len(d['annotations']):,} 個框")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--data", type=Path, default=HERE / "data")
    a.add_argument("--run", type=Path, default=HERE / "runs" / "full")
    a.add_argument("--epochs", type=int, default=15)
    a.add_argument("--lr-drop", type=int, default=12)
    a.add_argument("--batch", type=int, choices=(1, 2, 4, 8, 16))
    a.add_argument("--workers", type=int, default=min(10, os.cpu_count() or 2))
    a.add_argument("--smoke", action="store_true")
    a = a.parse_args()
    a.data, a.run = a.data.resolve(), a.run.resolve()

    import torch

    if torch.cuda.is_available():
        gb = torch.cuda.get_device_properties(0).total_memory / 1e9
        name = torch.cuda.get_device_name(0)
        auto = 16 if gb >= 70 else 8 if gb >= 35 else 4 if gb >= 20 else 2 if gb >= 11 else 1
    elif a.smoke:
        name, gb, auto = "沒有 NVIDIA 顯示卡，只做小測試", 0, 2
    else:
        sys.exit("找不到 NVIDIA 顯示卡（torch.cuda.is_available() 是 False）。Windows 請照 HANDOFF.md 裝 CUDA 版的 torch。")
    b = a.batch or auto
    print(f"{name}，{gb:.0f} GB，batch {b} × 累積 {16 // b}")

    run = a.run
    ck = newest(run)
    if a.smoke:
        run = a.run.parent / "smoke"
        shutil.rmtree(run, ignore_errors=True)
        run.mkdir(parents=True)
        a.epochs = int(re.findall(r"\d+", ck.name)[-1]) + 2 if ck else 1       # 有存檔就測「接著跑一輪」
    run.mkdir(parents=True, exist_ok=True)
    if not a.smoke and ck and int(re.findall(r"\d+", ck.name)[-1]) + 1 >= a.epochs:
        sys.exit(f"{ck.name} 已經是最後一輪，不用再跑")
    m = run / "metrics.csv"                     # 重新開始時套件會清掉 metrics.csv，先留一份
    if m.exists():
        m.rename(run / f"metrics_before_{time.strftime('%m%d_%H%M%S')}.csv")
    dataset(a.data, run / "dataset", "train_6000", a.smoke)

    from rfdetr import RFDETRLarge

    kw = dict(
        dataset_dir=str(run / "dataset"), output_dir=str(run), epochs=a.epochs, batch_size=b, grad_accum_steps=16 // b,
        lr=1e-4, lr_encoder=1.5e-4, lr_scheduler="step", lr_scheduler_kwargs=dict(lr_drop=a.lr_drop), seed=0,
        scale_jitter=False, aug_config=AUG, num_workers=a.workers, checkpoint_interval=1, tensorboard=True,
        log_per_class_metrics=True,
    )
    if ck:
        kw["resume"] = str(ck)
    print("從", ck.name if ck else "頭", "開始，跑到第", a.epochs, "輪", flush=True)
    (run / "run_config.json").write_text(json.dumps(kw | dict(gpu=name), indent=1), encoding="utf-8")
    t = time.time()
    RFDETRLarge().train(**kw)
    best = run / "checkpoint_best_total.pth"
    print(f"完成，{(time.time() - t) / 60:.0f} 分鐘。最好的模型：{best}" if best.exists() else "跑完了，但沒有 checkpoint_best_total.pth，請看上面的訊息")


if __name__ == "__main__":                      # Windows 的 DataLoader 需要這一行
    main()
