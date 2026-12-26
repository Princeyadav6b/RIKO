"""Isaac Lab 3.0 ka task: Isaac-Velocity-Flat-Humanoid-V3"""
import importlib.util
import os

import gymnasium as gym


def _usd_plugins():
    """MJCF -> USD importer ke PhysX schema OpenUSD ko pehle se dikhane hain, warna `PhysxJointAPI` nahi milta aur robot load nahi hota (Isaac Lab 3.0.0)"""
    s = importlib.util.find_spec("isaacsim.asset.importer.utils") if importlib.util.find_spec("isaacsim") else None
    for d in (s.submodule_search_locations if s else []):
        d = os.path.join(d, "impl", "schemas"); old = os.environ.get("PXR_PLUGINPATH_NAME", "")
        if os.path.isfile(os.path.join(d, "plugInfo.json")) and d not in old.split(os.pathsep): os.environ["PXR_PLUGINPATH_NAME"] = os.pathsep.join(filter(None, (old, d)))


_usd_plugins()

gym.register(id="Isaac-Velocity-Flat-Humanoid-V3", entry_point="isaaclab.envs:ManagerBasedRLEnv", disable_env_checker=True,
             kwargs={"env_cfg_entry_point": f"{__name__}.task:HumanoidV3FlatEnvCfg", "rsl_rl_cfg_entry_point": f"{__name__}.task:HumanoidV3PPORunnerCfg", "default_agent": "rsl_rl"})
