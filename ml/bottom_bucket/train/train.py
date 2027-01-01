"""訓練底部相機的桶子模型（RF-DETR Small，512×512）。

  python train.py <資料夾> <輸出> [--weights v2small.pth] [--epochs 40] [--batch 16] [--seed 0]

不給 --weights 就從官方的 COCO 權重開始（會自動下載）。
"""
import argparse
import json
import os
import time


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('data')
    a.add_argument('out')
    a.add_argument('--weights')
    a.add_argument('--epochs', type=int, default=40)
    a.add_argument('--batch', type=int, default=16)
    a.add_argument('--seed', type=int, default=0)
    a.add_argument('--workers', type=int, default=min(8, os.cpu_count() or 2))
    a = a.parse_args()
    assert not os.path.exists(f'{a.out}/checkpoint_best_total.pth'), f'{a.out} 裡已經有訓練好的模型，換個名字'
    if a.weights:
        a.weights = os.path.abspath(a.weights)      # 只給檔名的話，套件會去自己的權重資料夾找
        assert os.path.exists(a.weights), a.weights
    import torch
    import unclip                                   # noqa: F401  框可以超出畫面；擴增也在裡面
    from rfdetr import RFDETRSmall
    kw = dict(dataset_dir=a.data, output_dir=a.out, epochs=a.epochs, batch_size=a.batch, grad_accum_steps=max(16 // a.batch, 1),
              lr=1e-4, lr_encoder=1.5e-4, lr_scheduler='step', lr_scheduler_kwargs=dict(lr_drop=max(1, int(a.epochs * .8))), seed=a.seed,
              scale_jitter=False, aug_config={}, augmentation_backend='torchvision', num_workers=a.workers, tensorboard=False, log_per_class_metrics=True,
              run_test=False, checkpoint_interval=1000)
    os.makedirs(a.out, exist_ok=True)
    json.dump(kw | dict(weights=a.weights), open(f'{a.out}/run_config.json', 'w'), indent=1)
    t = time.time()
    m = RFDETRSmall(**(dict(pretrain_weights=a.weights, num_classes=3) if a.weights else {}))
    m.train(**kw)
    print('DONE', a.out, round((time.time() - t) / 60, 1), '分鐘', sorted(os.listdir(a.out)), torch.cuda.max_memory_allocated() // 2 ** 20 if torch.cuda.is_available() else '', flush=True)


if __name__ == '__main__':
    main()
