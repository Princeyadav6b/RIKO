import time, glob, os
import cadquery as cq

for f in sorted(glob.glob('/home/user/render_work/step/*.step')):
    name = os.path.splitext(os.path.basename(f))[0]
    out = f'/home/user/render_work/stl/{name}.stl'
    if os.path.exists(out):
        continue
    t = time.time()
    shp = cq.importers.importStep(f)
    cq.exporters.export(shp, out, tolerance=0.15, angularTolerance=0.25)
    print(name, 'done', round(time.time() - t, 1), 's', os.path.getsize(out) // 1024, 'KB', flush=True)
print('ALL_DONE', flush=True)
