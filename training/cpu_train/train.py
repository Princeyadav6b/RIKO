"""python train.py --iters 3000            (naya)
python train.py --resume logs/x.pt      (aage badhao)"""
import argparse, os, sys, time, torch
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import env as E
from rsl_rl.runners import OnPolicyRunner
p = argparse.ArgumentParser(); A = p.add_argument
A("--envs", type=int, default=512); A("--iters", type=int, default=3000); A("--threads", type=int, default=os.cpu_count()); A("--steps", type=int, default=24)
A("--resume"); A("--log", default="logs/walk"); A("--seed", type=int, default=1); A("--push", type=float, default=.4); A("--pen0", type=float, default=.2); A("--std", type=float, default=0); A("--lr", type=float, default=1e-3)
a = p.parse_args(); torch.manual_seed(a.seed); torch.set_num_threads(a.threads)
cfg = dict(num_steps_per_env=a.steps, save_interval=50, logger="tensorboard", obs_groups=dict(actor=["actor"], critic=["critic"]), check_for_nan=False, run_name="",
           actor=dict(class_name="MLPModel", hidden_dims=[256, 128, 64], activation="elu", obs_normalization=True, distribution_cfg=dict(class_name="GaussianDistribution", init_std=.8, std_type="scalar")),
           critic=dict(class_name="MLPModel", hidden_dims=[256, 128, 64], activation="elu", obs_normalization=True),
           algorithm=dict(class_name="PPO", num_learning_epochs=3, num_mini_batches=4, learning_rate=a.lr, schedule="adaptive", gamma=.99, lam=.95, entropy_coef=.004, desired_kl=.01, max_grad_norm=1.,
                          value_loss_coef=1., use_clipped_value_loss=True, clip_param=.2, symmetry_cfg=dict(use_data_augmentation=True, use_mirror_loss=False, mirror_loss_coeff=0., data_augmentation_func=E.mirror)))
env = E.Env(a.envs, a.threads, seed=a.seed, push=a.push, pen0=a.pen0); r = OnPolicyRunner(env, cfg, log_dir=a.log)
if a.resume: r.load(a.resume)
if a.std: r.alg.get_policy().distribution.std_param.data.fill_(a.std)
r.learn(a.iters, init_at_random_ep_len=True)
