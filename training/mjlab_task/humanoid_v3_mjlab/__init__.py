"""mjlab ka task: Mjlab-Velocity-Flat-Humanoid-V3. `uv pip install -e .` ke baad `train` ise khud dhoondh leta hai."""
from mjlab.tasks.registry import register_mjlab_task
from mjlab.tasks.velocity.rl import VelocityOnPolicyRunner
from .task import env_cfg, rl_cfg

register_mjlab_task("Mjlab-Velocity-Flat-Humanoid-V3", env_cfg(), env_cfg(play=True), rl_cfg(), VelocityOnPolicyRunner)
