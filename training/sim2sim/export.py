"""checkpoint (.pt) -> policy.onnx.  python export.py /path/model_3000.pt ../policy/walk.onnx
CPU trainer aur mjlab dono ke checkpoint chalte hain (mjlab khud bhi .onnx banata hai)."""
import sys
import numpy as np, torch, torch.nn as nn, onnxruntime as ort
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent.parent / "robot"))
import contract as C

src, dst = sys.argv[1:3]
sd = torch.load(src, map_location="cpu", weights_only=False)["actor_state_dict"]
lin = sorted({k.rsplit(".", 1)[0] for k in sd if k.startswith("mlp.") and k.endswith("weight")}, key=lambda k: int(k.split(".")[1]))


class Net(nn.Module):
    def __init__(s):
        super().__init__(); L = []
        for i, k in enumerate(lin):
            w = sd[k + ".weight"]; l = nn.Linear(w.shape[1], w.shape[0]); l.weight.data, l.bias.data = w.clone(), sd[k + ".bias"].clone(); L += [l] + ([nn.ELU()] if i < len(lin) - 1 else [])
        s.f = nn.Sequential(*L); s.register_buffer("m", sd["obs_normalizer._mean"].reshape(1, -1)); s.register_buffer("d", sd["obs_normalizer._std"].reshape(1, -1) + 1e-2)

    def forward(s, obs): return s.f((obs - s.m) / s.d)


n = Net().eval(); x = torch.randn(5, C.OBS_DIM)
torch.onnx.export(n, (torch.zeros(1, C.OBS_DIM),), dst, input_names=["obs"], output_names=["action"], dynamo=False, opset_version=17, dynamic_axes={"obs": {0: "n"}, "action": {0: "n"}})
import onnx
m = onnx.load(dst)
for k, v in dict(joint_names=",".join(C.POLICY_JOINTS), action_scale=".25", rate_hz="50", gait_period=str(C.GAIT_T), source=src).items(): e = m.metadata_props.add(); e.key, e.value = k, v
onnx.save(m, dst)
print("export:", dst, "| torch se farak", float(np.abs(ort.InferenceSession(dst).run(None, {"obs": x.numpy()})[0] - n(x).detach().numpy()).max()))
