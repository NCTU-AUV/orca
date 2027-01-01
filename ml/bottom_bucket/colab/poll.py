# 看進度，約 5 分鐘後結束；run.sh 會一直重跑它。連線斷掉也沒關係，訓練在 runner.py 裡
import subprocess,os,time,glob,csv
B='/content/b_'+PACK[:8]
for _ in range(10):
    alive=subprocess.run(['pgrep','-f','runner.py'],capture_output=True).returncode==0; done=os.path.exists(B+'/ALL_DONE')
    if done or not alive: break
    time.sleep(30)
print(open(B+'/runner.log',errors='replace').read()[-400:])
for f in sorted(glob.glob(B+'/out/*/metrics.csv')):
    R=[x for x in csv.DictReader(open(f)) if x.get('val/ema_mAP_50_95')]
    if R: print(f.split('/')[-2],'epoch',R[-1].get('epoch'),'mAP50-95 '+R[-1]['val/ema_mAP_50_95'][:5],'| AP',{k.split('/')[-1]:v[:5] for k,v in R[-1].items() if k.startswith('val/ema_AP/')})
if not done:
    for l in glob.glob(B+'/out/*.log'):
        e=[x for x in open(l,errors='replace').read().replace('\r','\n').split('\n') if 'Error' in x]
        if e: print(os.path.basename(l),e[-1][:300])
print('STATE','done' if done else 'running' if alive else 'dead')
