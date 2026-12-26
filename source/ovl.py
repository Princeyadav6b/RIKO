"""where do two parts overlap: ovl.py A B [A B ...] -> volume and boxes of the common solids"""
import sys; from tess import load
a=sys.argv[1:]
for p,q in zip(a[::2],a[1::2]):
    try: c=load(p).intersect(load(q))
    except Exception as e: print(p,q,'ERR',e); continue
    S=sorted(c.Solids(),key=lambda s:-s.Volume()); print(p,'|',q,round(sum(s.Volume() for s in S)))
    for s in S[:6]: b=s.BoundingBox(); print('   %7.1f  x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f'%(s.Volume(),b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax))
