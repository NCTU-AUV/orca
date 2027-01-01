# 在 Colab 機器上獨立跑（不靠連線）：依序訓練 runs.json 裡的每一組，一組壞掉不影響下一組
import json,subprocess,time,traceback,os
for name,arg in json.load(open('runs.json')):
    try:
        if os.path.exists(f'out/{name}/checkpoint_best_total.pth'): print(name,'已經有了',flush=True); continue
        t=time.time(); c=subprocess.run(['bash','-c',f'exec python train.py data out/{name} {arg} > out/{name}.log 2>&1']).returncode
        print(name,'exit',c,round((time.time()-t)/60,1),'分鐘',flush=True)
    except Exception: traceback.print_exc()
open('ALL_DONE','w').write('ok')
