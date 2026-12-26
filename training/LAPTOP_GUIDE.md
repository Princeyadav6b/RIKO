# Linux + RTX 5070 laptop (8 GB) par humanoid ko chalna sikhana

**Ye guide V3 robot (48.42 kg) ki hai.** V2 wali training aapke laptop par pehle ho chuki hai to Step 0 aur 1 ke baad seedha Step 2 (naye folder mein naya venv) karein. V2 ka folder waisa hi rehne dein.

Upar se neeche, ek-ek command copy karein. Har step ke baad likha hai ki kya dikhna chahiye.
**Wo na dikhe to aage mat badhein**, neeche "Error aaye to" dekhein.

## Training hoti kaise hai (2 minute mein)

Aap robot ko chalna *program* nahi karte. Wo khud seekhta hai, jaise bachcha gir-gir kar seekhta hai:

1. GPU ke andar aapke robot ki **1024 copy** ek saath banti hain.
2. Ek chhota neural network (**policy**) har 0.02 s mein joint, gyro aur command dekh kar 21 joint ko batata hai ki kahan jaana hai.
3. Har copy ko **number (reward)** milte hain: maangi speed par chale to plus; gire, pair ghisate ya motor garam kare to minus.
4. Har thodi der mein network ko un harkaton ki taraf badla jaata hai jinse zyada number mile. Ye ek **iteration** hai.
5. Hazaaron iteration baad robot chalne lagta hai. Har copy ka wazan, friction aur battery thodi alag hoti hai, taaki policy asli duniya mein bhi tike.

Ant mein ek chhoti file milti hai, **`walk.onnx`**. Yahi robot ka "chalne wala dimaag" hai.

| Cheez | Aapke laptop par |
|---|---|
| mjlab se training | Haan. **Yahin se shuru karein** |
| Isaac Lab 3.0 (Newton) | Haan. Isi GPU (RTX 5070 Laptop, 8 GB) par doosre log chala chuke hain |
| ROS 2 + MuJoCo mein test | Haan |
| Isaac Sim (aapke paas downloaded) | Sirf robot *dekhne* ke liye, Step 10. Official minimum 16 GB VRAM hai, isliye 8 GB par training ismein mat karein |

Disk: mjlab ~7 GB, Isaac Lab ~10 GB, ROS 2 alag se. Kul **40 GB khali** rakhein.

---

## Step 0. Linux taiyaar karein

```bash
lsb_release -d                                                    # Ubuntu ka version
sudo apt update && sudo apt install -y git curl unzip ffmpeg build-essential
nvidia-smi
```

**Dikhna chahiye:** `RTX 5070` aur Driver Version **580 ya upar**. Na dikhe ya purana ho to:

```bash
sudo ubuntu-drivers install && sudo reboot
```

mjlab aur Isaac Lab Ubuntu 22.04 aur 24.04 dono par chalte hain. **ROS 2 Jazzy (Step 8) ko Ubuntu 24.04 chahiye.**

## Step 1. Project laptop mein laayein

`humanoid_v3_training.zip` download karein, phir:

```bash
cp ~/Downloads/humanoid_v3_training.zip ~/
cd ~ && unzip humanoid_v3_training.zip && ls humanoid_v3_training
```

**Dikhna chahiye:** `cpu_train  isaaclab_task  mjlab_task  policy  robot  ros2_ws  sim2sim ...`

## Step 2. mjlab install

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.bashrc

cd ~/humanoid_v3_training
uv venv --python 3.12 .venv-mjlab
source .venv-mjlab/bin/activate
uv pip install onnxruntime onnx tensorboard mediapy -e ./mjlab_task
```

Kuch GB download honge. Phir jaanch:

```bash
python -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name())"
```

**Dikhna chahiye:** `True NVIDIA GeForce RTX 5070 Laptop GPU`

> Har nayi terminal mein pehle ye do line: `cd ~/humanoid_v3_training` aur `source .venv-mjlab/bin/activate`

## Step 3. Pehle meri seekhi hui policy dekhein

Isse pata chalega ki robot aur window theek hain, training se pehle hi:

```bash
cd ~/humanoid_v3_training/sim2sim
python sim2sim.py --view --vx 0.5 --time 20
```

**Dikhna chahiye:** window mein robot chalta hua. Window na khule to `python sim2sim.py --vx 0.5` se sirf number dekhein (`"ok": true`).

## Step 4. Chhota test (5 minute)

```bash
cd ~/humanoid_v3_training
train Mjlab-Velocity-Flat-Humanoid-V3 --env.scene.num-envs 1024 --agent.max-iterations 20 --agent.run-name test
```

Pehli baar GPU ka code banta hai, isliye kuch minute screen ruki lag sakti hai. **Doosri terminal** mein GPU dekhein:

```bash
watch -n 1 nvidia-smi
```

| Kya hua | Kya karein |
|---|---|
| 20 iteration poore, memory 7500 MiB se kam | Sab theek, Step 5 par jaayein |
| `out of memory` | Browser aur Isaac Sim band karein. Phir bhi aaye to 1024 ki jagah **512** |

1024 robot ki physics lagbhag 0.4 GB leti hai (CPU par naapa, ek robot ~0.4 MB), upar se CUDA ki apni memory. 8 GB mein aaram se aana chahiye.

## Step 5. Asli training

Charger laga ho, Performance mode on ho, **sleep band** ho (Settings > Power > Automatic Suspend = Off), laptop ke neeche hawa ho.

```bash
cd ~/humanoid_v3_training && source .venv-mjlab/bin/activate
train Mjlab-Velocity-Flat-Humanoid-V3 --env.scene.num-envs 1024 --agent.max-iterations 6000 --agent.run-name pehla
```

**Samay:** aapke laptop par pehli training (1024 robot, 6000 iteration) **55 minute 38 second** mein hui, ~40,600 step har second.

**1024 se nuksaan?** Har iteration mein data kam milta hai (4096 ka chauthai), isliye iteration zyada lag sakte hain. Badle mein har iteration jaldi hota hai aur memory kam lagti hai.
Meri chalne wali policy sirf **512** copy aur 2500 iteration se bani thi. Aapki 6000 iteration mein uska lagbhag 5 guna data hoga.

Beech mein rokna ho: `Ctrl + C`. Har 200 iteration par file save hoti hai. Wahin se aage:

```bash
train Mjlab-Velocity-Flat-Humanoid-V3 --env.scene.num-envs 1024 --agent.max-iterations 3000 --agent.resume True
```

(`max-iterations` yahan *aur kitne* hai, kul nahi)

## Step 6. Seekh raha hai ya nahi

Doosri terminal mein, phir browser mein **http://localhost:6006** kholein:

```bash
cd ~/humanoid_v3_training && source .venv-mjlab/bin/activate
tensorboard --logdir logs
```

| Number | Shuru mein | Achha | Matlab |
|---|---|---|---|
| `Mean episode length` | ~50 | 900+ (max 1000) | kitni der nahi gira |
| `Episode_Reward/lin` | ~0.02 | 1.4+ (max 2) | maangi speed par chal raha hai |
| `Episode_Reward/ref`, `gait` | ~0 | badhte rahein | pair baari-baari uth rahe hain |
| `Episode_Reward/ang` | ~0.01 | 0.6+ | theek se mud raha hai |

"Achha" wale number meri CPU training ke hain, jisse chalne wali policy bani.

**Dhokha:** episode length 900+ par `lin` 0.8 se neeche atka hai to robot bas *khada* hai, chal nahi raha. Meri pehli teen training mein yahi hua tha.
1500 iteration baad bhi aisa ho to training rok kar mujhe number bhejein.

Apna robot aankhon se dekhna ho (training ke beech bhi, par memory lega):

```bash
play Mjlab-Velocity-Flat-Humanoid-V3 --checkpoint-file latest --num-envs 4 --viewer viser
```

Browser mein **http://localhost:8080** kholein. Robot ko khud chalane ke liye daayi taraf ke panel mein:

1. **Scene > Select**: kaunsa robot (0 se 3). **Track camera** par tick, taaki camera saath chale.
2. **Commands > Twist > Enable** par tick. Bina iske har robot ko 7-7 second ki apne aap chuni hui speed milti hai, kabhi-kabhi zero bhi.
3. `lin_vel_x` = 0.5 (aage). Peeche -0.3 tak, `lin_vel_y` ±0.2, `ang_vel_z` ±0.5. Isse zyada par train nahi hua, robot gir sakta hai.

## Step 7. ONNX banayein aur exam lein

```bash
cd ~/humanoid_v3_training/sim2sim
python export.py "$(ls -t ../logs/rsl_rl/humanoid_v3_velocity/*/model_*.pt | head -1)" ../policy/meri_policy.onnx

python sim2sim.py --policy ../policy/meri_policy.onnx --vx 0.5      # ek test
python sim2sim.py --policy ../policy/meri_policy.onnx --view        # window
python sim2sim.py --policy ../policy/meri_policy.onnx --exam        # poora exam, 23 halaat x 5 = 115 test
```

Exam mein 1 se 2 minute lagte hain. **Pass:** har line `5/5 khada`, aur `mila` wali speed `command` ke paas (0.1 m/s ke andar; 6 deg dhalaan par 0.15 tak chalega).
Tulna ke liye: `policy/exam.txt` (meri V3 policy, 115/115).

**Motor ki garmi bhi dekhein:** `python sim2sim.py --policy ../policy/meri_policy.onnx --vx 0.7` ke ant mein `hot` aata hai. Koi motor `100% of continuous` se upar ho to wo policy asli robot par mat chalayein.
V2 par bani purani `meri_policy.onnx` V3 par mat lagayein: V2 wali policies V3 par girti nahi, par takhne ke chhote motor ko garam karti hain.
Aapki policy pass ho to use asli bana dein:

```bash
cp ../policy/walk.onnx ../policy/walk_purani.onnx
cp ../policy/meri_policy.onnx ../policy/walk.onnx
```

---

## Step 7b. Dhalaan

V3 ki training mein dhalaan (0 se 7 deg, har disha) aur thoda tedha IMU (2 deg tak) shuru se shaamil hai. Alag se kuch nahi karna.

## Step 8. ROS 2 (exam pass hone ke baad)

**Nayi terminal** kholein, usme mjlab wala venv chalu **nahi** hona chahiye.

```bash
sudo apt install -y software-properties-common curl python3-pip
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions
pip install --break-system-packages "mujoco>=3.12" onnxruntime python-can

echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'export HUMANOID_TRAINING=~/humanoid_v3_training' >> ~/.bashrc
source ~/.bashrc

cd ~/humanoid_v3_training/ros2_ws && colcon build
echo 'source ~/humanoid_v3_training/ros2_ws/install/setup.bash' >> ~/.bashrc && source ~/.bashrc
```

**Terminal 1**, nakli robot + policy:

```bash
ros2 launch humanoid_v3_control sim.launch.py view:=true
```

**Terminal 2**, khada karo, phir chalao:

```bash
ros2 service call /policy_node/stand std_srvs/srv/Trigger
sleep 4
ros2 service call /policy_node/walk std_srvs/srv/Trigger
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keyboard: `i` aage, `,` peeche, `j` / `l` mudna. Button **daba kar rakhein**; chhodte hi 0.5 s mein robot ruk jaata hai (safety).
Bina button ke lagataar chalana ho:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}}"
```

**Terminal 3**, motor dheele (emergency):

```bash
ros2 service call /policy_node/damp std_srvs/srv/Trigger
```

## Step 9. Isaac Lab (marzi ho to)

Wahi robot, wahi reward, NVIDIA ke tool mein. mjlab se policy ban gayi to iski zaroorat nahi.

```bash
cd ~ && git clone --depth 1 -b release/3.0.0 https://github.com/isaac-sim/IsaacLab && cd IsaacLab
uv sync --extra importers --extra viser
source .venv/bin/activate
uv pip install -e ~/humanoid_v3_training/isaaclab_task onnxruntime      # hamesha uv sync ke BAAD

# training
isaaclab train --rl_library rsl_rl --task Isaac-Velocity-Flat-Humanoid-V3 --num_envs 1024 --max_iterations 6000 physics=newton_mjwarp

# wahin se aage
isaaclab train --rl_library rsl_rl --task Isaac-Velocity-Flat-Humanoid-V3 --num_envs 1024 --max_iterations 3000 --checkpoint latest physics=newton_mjwarp

# dekhna: http://localhost:8080
isaaclab play --rl_library rsl_rl --task Isaac-Velocity-Flat-Humanoid-V3 --num_envs 4 --checkpoint latest --viz viser
```

`--resume` mat likhein: wo bina bataye iteration 0 se shuru kar deta hai. `--checkpoint latest` sahi hai.
Exam ke liye iski file bhi Step 7 ke `export.py` se nikalti hai (mjlab wale venv mein):
`python export.py "$(ls -t ~/IsaacLab/logs/rsl_rl/humanoid_v3_flat/*/model_*.pt | head -1)" ../policy/meri_policy.onnx`

## Step 10. Aapka downloaded Isaac Sim

Training ke liye iski zaroorat **nahi** hai: Isaac Lab 3.0 apne Newton engine se train karta hai. Pehle version dekhein:

```bash
cat ~/isaacsim/VERSION 2>/dev/null || find ~ -maxdepth 6 -iname "*isaac*sim*" -not -path "*/.cache/*" 2>/dev/null | head
```

| Version | Matlab |
|---|---|
| 6.2 | Isaac Lab 3.0 isi version ke liye bana hai |
| Koi aur (5.1, 6.0, 6.1, 6.3) | Isaac Lab 3.0 ke saath na jodein. Sirf robot dekhne ke liye rakhein |

Robot dekhna ho to (training band karke, dono ek saath 8 GB mein mushkil hai):

```bash
cd ~/isaacsim && ./isaac-sim.sh
```

Phir **File > Import** mein `~/humanoid_v3_training/robot/humanoid_v3.urdf` chunein. 8 GB official minimum (16 GB) se kam hai, to ye dheema ho sakta hai ya band bhi ho sakta hai.

---

## Error aaye to

| Error | Ilaaj |
|---|---|
| `nvidia-smi` nahi chalta | `sudo ubuntu-drivers install && sudo reboot`. Secure Boot on ho to reboot par neeli screen mein "Enroll MOK" karein |
| `out of memory` | Isaac Sim aur browser band karein, phir `--env.scene.num-envs 512` |
| `torch.cuda.is_available()` = `False` | Driver 580 se purana hai, update karein |
| `eglQueryString` wala error | training: `export MUJOCO_GL=disable`; window: `export MUJOCO_GL=glfw` |
| `invalid keyword: 'pos'` | Galat MuJoCo. `pip install mjlab` mat karein, Step 2 ka command chalayein |
| `train: command not found` | `source .venv-mjlab/bin/activate` bhool gaye |
| `ros2` mein `No module named mujoco` | venv chalu hai: `deactivate`, phir `colcon build` dobara |
| Training ke beech laptop dheema ya garam | Charger, Performance mode, cooling pad |

## Kya jaancha, kya nahi

**Chala kar dekha** (bina GPU wali Linux machine par): Step 2, 4, 5, 6, 7 aur 9 ke install, train, resume, play aur export commands, zyada tar kam robot ke saath, aur `train` 1024 robot ke saath bhi (2 se 4 iteration);
Step 8 ka ROS 2 hissa (build, launch, stand, walk, damp).

**Aapke laptop par chal chuka:** install, 6000 iteration ki training, `play` viewer (24 December).

**Nahi dekha:** Step 0 aur Step 8 ke `apt` commands (Step 8 wale official ROS guide se hain); Isaac Sim mein robot import; robot wali window.

Sources: [Isaac Lab, RTX 5070 Laptop par test](https://github.com/andresdiazaguilar/isaaclab-newton-tutorials),
[ROS 2 Jazzy install](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
[Isaac Lab 3.0 install](https://isaac-sim.github.io/IsaacLab/v3.0.0/source/isaaclab/installation.html),
[Isaac Sim requirements](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html)
