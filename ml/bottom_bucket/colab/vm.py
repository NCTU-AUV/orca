# 在 Colab 機器上跑：解開、安裝、測外掛，都過了才讓 runner.py 在背景開始訓練。前面會接上 PACK（pack.tar 的 sha256）和 RUNS
import subprocess,os,json,hashlib,glob
B='/content/b_'+PACK[:8]
def r(c,n=1200):
    p=subprocess.run('set -o pipefail; '+c,shell=True,text=True,errors='replace',capture_output=True,executable='/bin/bash'); print((p.stdout+p.stderr)[-n:],flush=True); return p.returncode
def alive(): return subprocess.run(['pgrep','-f','runner.py'],capture_output=True).returncode==0
os.makedirs(B+'/out',exist_ok=True)
if not os.path.exists(B+'/ready'):
    with open('/content/pack.tar','wb') as f:
        for p in sorted(glob.glob(f'/content/{PACK}.*')): f.write(open(p,'rb').read())
    assert hashlib.sha256(open('/content/pack.tar','rb').read()).hexdigest()==PACK,'上傳的包不完整'
    assert r(f'cd {B} && tar xf /content/pack.tar && ls && ls data/train | wc -l')==0
    assert r('pip install -q "rfdetr[train]==1.12.0" pycocotools 2>&1 | tail -3')==0
    r('pip list 2>/dev/null | grep -i -E "^(rfdetr|torch|torchvision|numpy|kornia|albumentations) "; nvidia-smi --query-gpu=name,memory.total --format=csv,noheader; nproc')
    assert r(f'cd {B} && python test_unclip.py data_mini 2>&1 | tail -12')==0,'外掛測試沒過'
    open(B+'/ready','w').write('ok')
if not alive() and not os.path.exists(B+'/ALL_DONE'):
    json.dump(RUNS,open(B+'/runs.json','w')); subprocess.Popen('exec python runner.py > runner.log 2>&1',shell=True,cwd=B,start_new_session=True)
print('STARTED',B)
