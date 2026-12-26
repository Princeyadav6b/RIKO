"""humanoid_v3_training folder dhoondhna. HUMANOID_TRAINING env var se badal sakte hain."""
import os
import sys
from pathlib import Path

ROOT = Path(os.environ.get("HUMANOID_TRAINING", Path.home() / "humanoid_v3_training"))
for d in ("robot", "sim2sim"): sys.path.insert(0, str(ROOT / d))
if not (ROOT / "robot" / "contract.py").exists(): raise SystemExit(f"{ROOT} mein robot/contract.py nahi mila. `export HUMANOID_TRAINING=/path/humanoid_v3_training` karein")
