import json, numpy as np, glob; from router import tube_mesh
def load():
    o=[]
    for f in('body','head'):
        try: o+=json.load(open(f'/tmp/body/wires_{f}.json'))
        except FileNotFoundError: pass
    return o
