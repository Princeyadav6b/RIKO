# Humanoid V3 ko train karna: Isaac Lab, mjlab, MuJoCo, ROS 2

**Is folder mein ek seekhi hui policy pehle se hai**, jo isi V3 robot par sikhayi gayi hai (hissa 9). Video: `policy/walk.mp4`.

**RTX 5070 laptop (8 GB)? Seedha `LAPTOP_GUIDE.md` kholein**, usme har step ke command hain. Ye file baaki jaankari ke liye hai.

Robot: **V3, 48.42 kg, 1.72 m**, 29 joint. Purana V2 (64.25 kg) alag folder `humanoid_training` mein hai; dono ke naam alag hain, isliye ek saath rakh sakte hain. Policy 21 joint chalati hai; gardan aur kalai apni jagah par rehte hain.

## Poora raasta

```
robot/ (model + niyam)  ->  GPU par training  ->  sim2sim exam  ->  ROS 2 sim  ->  latka hua asli robot  ->  zameen
     ho gaya               Isaac Lab / mjlab     MuJoCo            policy_node      can_node / board
```

Teeno trainer ek hi `robot/contract.py` (74 observation, 21 action) aur ek hi `robot/rewards.py` padhte hain.
Isliye ek jagah badlo, sab jagah badal jaata hai, aur ek ki policy doosre mein chalti hai.

| Tool | Kaam | GPU chahiye? |
|---|---|---|
| **mjlab** (MuJoCo-Warp) | Chalna sikhana. Sabse aasaan install, yahin se shuru karein | NVIDIA |
| **Isaac Lab 3.0** (Newton) | Wahi kaam NVIDIA ke tool mein. Isaac Sim ke bina chalta hai | NVIDIA |
| **Isaac Lab + Isaac Sim 6.2** | Camera, asli jaisa scene, PhysX | RTX 4080 16 GB ya upar, 32 GB RAM |
| **`cpu_train/`** | Bina GPU ke, dheema. Code samajhne aur chhote test ke liye | nahi |
| **`sim2sim/`** | Asli robot se pehle ka exam | nahi |
| **ROS 2 Jazzy** | Policy ko sensor aur motor se jodna | nahi |

GPU nahi hai to RTX 4090 kiraye par lein: December 2026 mein RunPod $0.34–0.89 per ghanta, Vast.ai lagbhag $0.42–0.47.

---

## 1. Training: mjlab (yahan se shuru)

Ubuntu 24.04 + NVIDIA driver. `uv` nahi hai to: `curl -LsSf https://astral.sh/uv/install.sh | sh`

```bash
cd ~/humanoid_v3_training
uv venv --python 3.12 .venv-mjlab && source .venv-mjlab/bin/activate
uv pip install onnxruntime onnx tensorboard mediapy -e ./mjlab_task                          # mjlab ka jaancha hua commit khud laata hai

play  Mjlab-Velocity-Flat-Humanoid-V3 --agent zero                       # pehle robot ko dekho
train Mjlab-Velocity-Flat-Humanoid-V3 --env.scene.num-envs 1024          # training
```

`pip install mjlab` (PyPI 1.6.0 ya 1.6.2) **mat karein**: wo MuJoCo 3.11 laata hai, jo is robot ki motor file nahi padh paata. MuJoCo 3.12 ya naya chahiye.

mjlab aur CPU training mein har robot ko 0 se 7 deg dhalaan aur 2 deg tak tedha IMU milta hai (`SLOPE_DEG`, `IMU_DEG` in `task.py`). **Isaac Lab wala task abhi samtal hi hai.**

Default 1024 robot hai (8 GB GPU ke liye). Bade GPU par `--env.scene.num-envs 4096` karein. Checkpoint `logs/rsl_rl/humanoid_v3_velocity/<tareekh>/model_*.pt` mein aate hain.

## 2. Training: Isaac Lab 3.0

```bash
git clone -b release/3.0.0 https://github.com/isaac-sim/IsaacLab ~/IsaacLab && cd ~/IsaacLab
uv sync --extra importers --extra viser && source .venv/bin/activate        # importers = robot ki MJCF file padhne ke liye, viser = browser viewer
uv pip install -e ~/humanoid_v3_training/isaaclab_task onnxruntime

isaaclab train --rl_library rsl_rl --task Isaac-Velocity-Flat-Humanoid-V3 --num_envs 1024 physics=newton_mjwarp
isaaclab play  --rl_library rsl_rl --task Isaac-Velocity-Flat-Humanoid-V3 --num_envs 4 --checkpoint latest --viz viser      # http://localhost:8080
# wahin se aage: train mein --checkpoint latest jodein (--resume nahi, wo 0 se shuru karta hai)
```

Isaac Sim wala (RTX card): `uv sync --extra importers --extra viser --extra isaacsim`, phir `physics=isaacsim_physx`.

Robot ki USD file pehli baar khud banti hai (`isaaclab_task/usd/`). Driver 580.65.06 ya naya.
Isaac Lab 2.3.2 aur purane mein security khami hai, wo na lein.

## 3. Bina GPU ke

```bash
cd cpu_train && python train.py --iters 6000                              # mjlab wala venv
python train.py --iters 6000 --resume logs/walk/model_1500.pt --pen0 1    # wahin se aage
```

## 4. Training theek chal rahi hai ya nahi

`tensorboard --logdir logs` kholein aur ye dekhein:

| Number | Kya matlab |
|---|---|
| `Mean episode length` -> 1000 | 20 s tak nahi girta |
| `lin` badhe | command wali speed pakad raha hai (max 2.0) |
| `gait`, `ref` badhe | pair ghadi ke hisaab se uth rahe hain |
| `fall_frac` -> 0 | girna band |

Lambi episode par bharosa mat karein: **sirf khada rehna bhi achha score deta hai.** Meri pehli do training mein yahi hua:
robot 10 s khada raha par chala nahi. Isliye har kuch sau iteration par sim2sim mein speed naapein.
Ilaaj: `contract.step_offset` policy ko chhota sa kadam pehle se de deta hai; policy use sudhaarti hai aur balance karti hai.

## 5. ONNX aur exam

```bash
cd sim2sim
python export.py ../logs/.../model_5000.pt ../policy/walk.onnx     # teeno trainer ke .pt isi se
python sim2sim.py --vx 0.5                 # number
python sim2sim.py --view                   # window
python sim2sim.py --video walk.mp4 --script demo      # pip install mediapy, sudo apt install ffmpeg
python sim2sim.py --exam                   # 23 halaat x 5 baar: dhakka, bojh, kam friction, dhalaan, tedha IMU, kam battery
python check_mjlab.py ../policy/walk.onnx --vx 0.4      # mjlab venv
python check_isaaclab.py ../policy/walk.onnx --vx 0.4   # Isaac Lab venv
```

**Asli robot par tabhi jaayein jab exam ki har line 5/5 ho** aur samtal zameen par speed ka farak 0.1 m/s se kam ho.

## 6. ROS 2

ROS 2 Jazzy, Ubuntu 24.04. ROS ka apt source jodne ke command `LAPTOP_GUIDE.md` ke Step 8 mein.

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions
pip install --break-system-packages "mujoco>=3.12" onnxruntime python-can
export HUMANOID_TRAINING=~/humanoid_v3_training
cd ~/humanoid_v3_training/ros2_ws && colcon build && source install/setup.bash

ros2 launch humanoid_v3_control sim.launch.py view:=true          # nakli robot + policy
ros2 service call /policy_node/stand std_srvs/srv/Trigger         # 3 s mein khada
ros2 service call /policy_node/walk  std_srvs/srv/Trigger         # policy chalu
ros2 run teleop_twist_keyboard teleop_twist_keyboard              # keyboard se chalao
ros2 service call /policy_node/damp  std_srvs/srv/Trigger         # motor dheele
```

| Topic | Type | Kaun bhejta hai |
|---|---|---|
| `/joint_states`, `/imu/data` | JointState, Imu | sim_node ya asli robot |
| `/cmd_vel` | Twist | keyboard, joystick ya Nav2 |
| `/joint_command` | JointState, 50 Hz | policy_node |
| `/robot_mode` | String: damp, hold, walk | policy_node |

Policy ko pata nahi chalta ki saamne sim hai ya asli robot. Asli robot par `sim_node` hata kar motor driver aur IMU node lagte hain.
Isaac Sim ka ROS 2 Bridge bhi yahi topic bhej sakta hai (camera aur LiDAR ke test ke liye); uska scene maine nahi banaya.

## 7. Asli robot par: isi kram mein

1. **Ek motor mez par.** `sudo ip link set can0 up type can bitrate 1000000 && sudo ip link set can0 txqueuelen 1000`, phir
   `ros2 run humanoid_v3_control can_node --ros-args -p joints:="['left_knee_joint']" -p buses:="['1:can0']" -p effort:=5.0`.
   Bus number `robot/robot_params.yaml` ke `can` hisse mein hai.
2. **Har motor ka SIGN aur OFFSET** `robot/joint_map.py` mein bharein. Abhi sab 1 aur 0 hain, yaani **bharne se pehle robot mat chalayein.**
3. **RS04, RS05 aur 10P naapein.** Inki rotor inertia aur friction mera andaaza hai. 10P ke manual mein speed do jagah alag likhi hai (125 rpm, aur graph mein 313 rpm tak); model mein kam wali lee hai. Naap kar `robot_params.yaml` badlein, `build_model.py` aur `test_model.py` chalayein, dobara train karein.
4. **Robot frame se latka kar:** stand, phir hawa mein walk. E-stop dabane se khada robot **gir jaata hai**, isliye rassi zaroori hai.
5. **Zameen par, rassi dheeli:** pehle 0.1 m/s, phir 0.3. Torque limit `effort` se dheere-dheere badhayein.
6. **Bina rassi:** 20 minute bina gire chalne ke baad.

### CAN ki had

Sab motors ko 1 kHz par chalana **sambhav nahi hai**: 1 Mbps par bus 0 aur 8 ko 220% jagah chahiye.

| Loop | Bus 0, 8 | Pair ki bus 1, 2, 6, 7 |
|---|---|---|
| 1 kHz | 220% | 94% |
| 500 Hz | 110% | 47% |
| **250 Hz** | **55%** | **24%** |

Bus 0 aur 8 ko 250 Hz par, pair ko 500 Hz tak rakhein. Policy 50 Hz par hai, isliye chalne par asar nahi.

### Motion board

Asli robot mein motor STM32H723 board se jude hain, Jetson T4000 se nahi. `can_node` sirf USB-CAN adapter se bench test ke liye hai.
Poore robot ke liye `robstride.py` aur `joint_map.py` ka hisaab board ke firmware (C) mein likhna hoga. **Ye abhi nahi bana.**

## 8. Chalne ke baad

| Kya | Tool |
|---|---|
| Seedhi, ubad-khabad zameen | isi task mein terrain badlein |
| Naach, haath hilana, insaan ki nakal | mjlab ka `Mjlab-Tracking-Flat-*` task + motion file |
| Ghar mein raasta dhoondhna | Nav2 + sir ka depth camera (Gemini 335), `/cmd_vel` par. V3 mein LiDAR nahi hai |
| Haath se cheez uthana | teleop se data -> LeRobot format -> GR00T N1.7 (inference 16 GB, fine-tuning 40 GB VRAM) |

## 9. Kya test hua, kya nahi

Sab kuch bina GPU wali machine par (2 core, 2 GB RAM). `policy/walk.onnx` **V3 robot par** sikhayi gayi hai (V2 ki policy se aage, 1950 iteration, CPU trainer).
Video: `policy/walk.mp4`. Poora result: `policy/exam.txt`.

| Kahan chalaya | Maanga | Mila | Gira |
|---|---|---|---|
| MuJoCo sim2sim, 23 halaat x 5 | 0.5 m/s | 0.50 m/s | 0 / 115 |
| mjlab (MuJoCo-Warp, CPU) | 0.5 m/s | 0.51 m/s | nahi |

`train Mjlab-Velocity-Flat-Humanoid-V3` 4 robot, 3 iteration CPU par chala kar dekha. Isaac Lab aur ROS 2 ka code V2 wala hi hai, naam aur robot badla hai;
V2 par wo chale the, **V3 par dobara nahi chalaye.**

**Takhne ki garmi:** V3 mein takhne ke motor chhote hain (10P, lagataar 9.5 N.m). V2 ki purani policy V3 par bhi 115/115 pass hoti thi, par 0.7 m/s par takhne ko
lagataar limit ka 171 % chalati thi: asli motor garam hokar band ho jaata. Nayi policy mein wo 65 % hai. Isiliye `robot/rewards.py` mein takhne ki garmi ka vazan 4 guna hai.
Apni training ke baad `sim2sim.py --vx 0.7` mein `hot` dekhein: **koi motor 100 % se upar ho to wo policy asli robot par mat chalayein.**

**kp, kd ka scale:** RS00, RS05 aur 10P mein CAN frame ka kp 0-500 aur kd 0-5 hai; RS03 aur RS04 mein 0-5000 aur 0-100. `robot/robstride.py` ab har motor ka sahi scale leta hai.
C firmware likhte waqt bhi yahi dhyan rakhein.

**Is policy ki kamzori:**
- Mudna: 0.4 rad/s maanga, 0.27 mila.
- 6 deg chadhai par 0.43 m/s aur utraai par 0.56 m/s (maanga 0.5); 5 deg tirchhi zameen par 0.04 m/s side mein khisakti hai.
- Side se 0.8 m/s tak ka dhakka 5/5 jhela, 1.0 par 0/5.

**Test nahi hua:** V3 par GPU training aur uska samay; Isaac Sim / PhysX; `view.launch.py` aur screen wale window;
asli RobStride motor, asli IMU, asli robot. Asli robot ka IMU node aur motion board ka firmware bana nahi hai.
