"""second stage of render.py: renders the saved scene in horizontal strips, one fresh process per strip (keeps memory under 2 GB)"""
import sys, os, math, subprocess, numpy as np
from PIL import Image
f,out=sys.argv[1:3]; ov=24
def span(i,n,H): return max(0,round(H*i/n)-ov*(i>0)),min(H,round(H*(i+1)/n)+ov*(i<n-1))
if len(sys.argv)>3:
    import bpy; i=int(sys.argv[3]); bpy.ops.wm.open_mainfile(filepath=f); bpy.context.preferences.edit.use_global_undo=False
    r=bpy.context.scene.render; W,H=r.resolution_x,r.resolution_y; n=max(1,math.ceil(W*H/1.0e6)); a,b=span(i,n,H)
    r.use_border=r.use_crop_to_border=True; r.border_min_x,r.border_max_x=0,1; r.border_min_y,r.border_max_y=1-b/H,1-a/H; r.filepath=f'/var/tmp/strip{i}.png'; bpy.ops.render.render(write_still=True); open('/var/tmp/strips.txt','w').write(f'{W} {H} {n}'); sys.exit()
i=0; n=1
while i<n:
    subprocess.run([sys.executable,os.path.abspath(__file__),f,out,str(i)],env=dict(os.environ,TMPDIR='/var/tmp'),check=True); W,H,n=map(int,open('/var/tmp/strips.txt').read().split()); i+=1
A=np.zeros((H,W,4),np.float32); K=np.zeros((H,1,1),np.float32); m=2*ov
for i in range(n):
    a,b=span(i,n,H); p=np.asarray(Image.open(f'/var/tmp/strip{i}.png').convert('RGBA'),np.float32); k=np.ones(p.shape[0],np.float32); b=a+p.shape[0]
    if i>0: k[:m]=np.linspace(.01,1,m)
    if i<n-1: k[-m:]=np.linspace(1,.01,m)
    k=k[:,None,None]; al=p[...,3:]/255; A[a:b]+=np.concatenate([p[...,:3]*al,p[...,3:]],2)*k; K[a:b]+=k
K[K==0]=1; A/=K; g=np.linspace(1.03,.94,H)[:,None,None]*np.array((205,210,211))[None,None]; o=A[...,:3]+g*(1-A[...,3:]/255); Image.fromarray(np.clip(o,0,255).astype('uint8')).save(out); print('FINISHED',out,W,H,n,'strips')
