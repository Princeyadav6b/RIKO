<div align="center">

# RIKO
### Open-source 172 cm humanoid robot: full design, CAD, wiring, 3D viewer and walking policy

[![Licence: MIT](https://img.shields.io/badge/licence-MIT-green.svg)](LICENSE)
[![Status](https://img.shields.io/badge/status-design%20%26%20simulation%20only-orange.svg)](#status)
[![Height](https://img.shields.io/badge/height-172%20cm-blue.svg)](#key-numbers)
[![Mass](https://img.shields.io/badge/mass-48.4%20kg-blue.svg)](#key-numbers)
[![Joints](https://img.shields.io/badge/body%20joints-29-blue.svg)](#key-numbers)
[![Simulation](https://img.shields.io/badge/sim%20test-115%2F115-brightgreen.svg)](#walking-policy-simulation)

<img src="renders/parts/00_exploded_robot.png" alt="RIKO V3 exploded view, all modules" width="760">

</div>

RIKO is a complete open-source humanoid robot design. It includes everything needed to study, rebuild or improve a full humanoid: mechanical CAD, a wiring harness, a 3D viewer, a MuJoCo model, a walking policy trained in simulation, and a build guide that lists every component with its price and where to buy it.

> **Status: design and simulation only.** The physical robot has not been built or tested. Read [Safety](#safety) before you power anything.

---

## Contents

- [Why RIKO](#why-riko)
- [Gallery](#gallery)
- [Key numbers](#key-numbers)
- [Architecture](#architecture)
- [Repository layout](#repository-layout)
- [Quick start](#quick-start)
- [Downloads (CAD STEP files)](#downloads-cad-step-files)
- [Walking policy (simulation)](#walking-policy-simulation)
- [Bill of materials and cost](#bill-of-materials-and-cost)
- [Comparison with other humanoids](#comparison-with-other-humanoids)
- [Safety](#safety)
- [Known limitations](#known-limitations)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [Third-party material](#third-party-material)
- [Licence](#licence)

---

## Why RIKO

Most open humanoid projects publish only a model, or only a control stack. RIKO publishes the whole chain, from the bolt to the policy:

| Layer | What you get |
|---|---|
| Mechanics | 2D drawings (DXF), 3D STEP models of the full robot and 9 modules, 668-screw fastener list |
| Electronics | 152-wire harness, CAN bus map, fuse plan, power budget, wiring diagram |
| Simulation | MuJoCo model (URDF and MJCF), mjlab task, Isaac Lab task |
| Control | Walking policy (ONNX), CAN motor driver code, ROS 2 workspace |
| Documentation | Build guide (English PDF, with index and component photos), engineering spec |
| Tools | Interactive 3D viewer that runs in a browser with no install |

## Gallery

| | |
|---|---|
| <img src="renders/01_front.png" alt="Front view" width="380"> | <img src="renders/02_back.png" alt="Back view" width="380"> |
| **Front view** | **Back view** |
| <img src="renders/04_walk.png" alt="Walking pose" width="380"> | <img src="renders/05_inside.png" alt="Inside view" width="380"> |
| **Walking pose** | **Internal layout** |
| <img src="renders/10_leg_exploded.png" alt="Exploded leg" width="380"> | <img src="renders/11_wave.png" alt="Waving" width="380"> |
| **Exploded leg** | **Waving** |
| <img src="renders/12_airflow.png" alt="Airflow" width="380"> | <img src="renders/13_face.png" alt="Face" width="380"> |
| **Cooling airflow** | **Face display** |

### Part-by-part renders

Each module is rendered on its own from the CAD STEP files in `hardware/cad_step/`.

| | | |
|---|---|---|
| <img src="renders/parts/01_Head.png" alt="Head" width="250"> | <img src="renders/parts/02_Neck.png" alt="Neck" width="250"> | <img src="renders/parts/03_Torso_Battery_Computer.png" alt="Chest, battery and computer" width="250"> |
| **Head** | **Neck** | **Chest, battery and computer** |
| <img src="renders/parts/04_Pelvis_Waist.png" alt="Pelvis and waist" width="250"> | <img src="renders/parts/05_Left_Arm_Hand.png" alt="Left arm and hand" width="250"> | <img src="renders/parts/06_Right_Arm_Hand.png" alt="Right arm and hand" width="250"> |
| **Pelvis and waist** | **Left arm and hand** | **Right arm and hand** |
| <img src="renders/parts/07_Left_Leg.png" alt="Left leg" width="250"> | <img src="renders/parts/08_Right_Leg.png" alt="Right leg" width="250"> | <img src="renders/parts/09_Outer_Covers.png" alt="Outer covers" width="250"> |
| **Left leg** | **Right leg** | **Outer covers** |

Renders are generated from the CAD in this repository. Use the [3D viewer](viewer/RIKO_viewer.html) to explore the robot interactively.

## Key numbers

| Item | Value |
|---|---|
| Height × width × depth | 1723 × 478 × 320 mm |
| Mass | 48.42 kg (from CAD; head 1.11 kg) |
| Body joints | 29: RS04 ×6, RS03 ×4, 10P ×11, RS00 ×5, RS05 ×3 |
| Hands | 2 × BrainCo Revo 2 Pro (11 joints each, bought) |
| Computer | NVIDIA Jetson T4000 (1200 FP4 TFLOPS, 64 GB) |
| Battery | 13S4P, 52 × Molicel P50B, 46.8 V, 936 Wh |
| Run time (calculated) | 3.5 h at 0.5 m/s, 2.6 h at 0.7 m/s |
| Fasteners | 668 screws (M3, M4, M5, M6, pins) |
| Wiring | 152 wires, 44.8 m |
| Joint ranges | Hip yaw −30..25°, knee 0..105°, ankle pitch −45..25°, shoulder pitch −170..45° |
| Estimated prototype cost | ₹40–52 lakh (estimate, see [cost section](#bill-of-materials-and-cost)) |

## Architecture

```mermaid
flowchart LR
    subgraph Brain
      J[Jetson T4000<br/>walking policy, vision]
    end
    subgraph Spine
      M1[Motion board 1<br/>STM32H723]
      M2[Motion board 2]
      M3[Motion board 3]
    end
    subgraph Power
      B[Battery 13S4P<br/>936 Wh]-->BMS[BMS]-->BUS[48 V bus]
      BUS-->CON[Contactor + fuses]-->DCDC[DC-DC 24/12/5 V]
      ES[Emergency stop] -.opens.-> CON
    end
    J -- USB / Ethernet --> M1 & M2 & M3
    M1 -- 9 CAN buses --> MOTORS[29 joint motors]
    M2 -- RS485 --> H1[Right hand]
    M3 -- RS485 --> H2[Left hand]
    DCDC --> J
```

The DC-DC converter sits before the contactor in the power chain, so the computer is planned to stay powered when the emergency stop cuts the motor power. Verify this on the bench before relying on it.

CAN bus plan (CAN 2.0, 1 Mbps; the three motion boards together provide 9 buses):

| Bus | Joints | Load at 250 Hz |
|---|---|---|
| 0 | Right arm | 55% at 250 Hz (110% at 500 Hz, so 250 Hz is the limit) |
| 1 / 2 | Right leg A / B | 47% at 500 Hz |
| 3 | Neck | |
| 4 | Waist | |
| 5 | Spare | |
| 6 / 7 | Left leg B / A | |
| 8 | Left arm | |

## Repository layout

```
RIKO/
├── README.md
├── LICENSE
├── docs/
│   ├── RIKO_Build_Guide.pdf          Full build guide (English, 20 pages)
│   ├── Humanoid_V3_engineering_spec.pdf   Engineering specification
│   └── build_guide.py                Script that builds the guide PDF
├── hardware/
│   ├── cad_2d/                       DXF drawings (general arrangement, plates)
│   ├── cad_step/                     STEP files (see Downloads; zipped, not in git)
│   ├── wiring/                       Wiring and parts workbook, wiring diagram PDF
│   └── mujoco/humanoid_v3_mujoco.xml MuJoCo model of the robot
├── viewer/RIKO_viewer.html           Interactive 3D viewer (offline, single file)
├── renders/                          CAD renders (PNG)
├── training/                         Policy, training code, simulation tasks, ROS 2
│   ├── policy/walk.onnx              Walking policy (simulation)
│   ├── robot/                        Robot parameters, model builder, tests
│   ├── sim2sim/                      Simulation and exam scripts
│   ├── mjlab_task/                   mjlab training task
│   ├── isaaclab_task/                Isaac Lab task
│   ├── ros2_ws/                      ROS 2 workspace
│   └── LAPTOP_GUIDE.md               Step-by-step laptop setup
└── source/                           Python scripts that generate CAD, wiring and drawings
```

## Quick start

**1. Look at the robot (2 minutes)**
Open `viewer/RIKO_viewer.html` in Chrome or Edge. Drag to rotate, scroll to zoom, click a part or wire to see its name.

**2. Read the numbers**
Open `hardware/wiring/Humanoid_V3_wiring_and_parts.xlsx`. The sheets are: wires, cable purchase, power, CAN map, screws, purchased parts and edge guards.

**3. Run the walking simulation (laptop)**
```bash
cd training
# see LAPTOP_GUIDE.md for the full environment setup
cd sim2sim
python sim2sim.py --vx 0.5      # prints "ok": true if the robot walks
python sim2sim.py --exam                # 23 conditions × 5 runs
```

**4. Rebuild the CAD and model from source**
```bash
cd source
bash chk.sh          # geometry checks (this was run on the original build)
```
`build_all.sh` has not been run end to end since it was last edited. The scripts were written for the original build environment, so paths may need changing.

**5. Read the build guide**
Open `docs/RIKO_Build_Guide.pdf`. Chapter 13 covers safety; chapter 14 lists where to buy every part.

## Downloads (CAD STEP files)

The STEP files are large (about 73 MB together), so they are **not stored in the git repository**. They are attached to a GitHub Release instead.

| File | Size | Contents |
|---|---|---|
| `RIKO_cad_step.zip` | 69 MB | `Humanoid_V3_full_robot_and_wiring.zip` (49 MB) and `Humanoid_V3_modules_01_to_09.zip` (24 MB) |

➡️ **[Download from the latest release](https://github.com/Princeyadav6b/RIKO/releases/latest)**

Unzip the archive, then unzip the inner files to get the `.step` models. Open them in FreeCAD, Fusion 360, Onshape or any STEP-capable CAD tool.

## Walking policy (simulation)

The policy is a neural network (ONNX) that takes the robot's joint state, IMU and velocity command, and outputs joint targets. It was trained in simulation only.

| Test | Result |
|---|---|
| Standing still | Stands, pelvis height 0.845 m |
| Walking commands 0.3 / 0.5 / 0.7 m/s | Measured 0.30 / 0.50 / 0.69 m/s |
| Exam (23 conditions × 5 runs) | **115 / 115 passed** |
| Side push 0.6 and 0.8 m/s | 5 / 5 passed each |
| Side push 1.0 m/s | 0 / 5 |
| Up / down 6° slope | Passed |
| Carrying 4 kg on the torso | Passed |
| mjlab check, 0.5 m/s | 0.51 m/s, no falls |
| Ankle motor load (sim) | 61–67% of continuous rating at 0.5–0.7 m/s |

**Weaknesses:** turning at 0.4 rad/s gives 0.27 rad/s; sideways walking at 0.15 m/s gives 0.12 m/s; on a 5° side slope it drifts 0.04 m/s.

## Bill of materials and cost

Full list with photos, prices, where to buy and India availability: **[build guide, chapters 5–14](docs/RIKO_Build_Guide.pdf)**.

| Group | Cost (₹ lakh) | Status |
|---|---|---|
| 29 joint motors (RobStride) | 5.18 | Price found (2026) |
| 2 hands (BrainCo Revo 2 Pro) | 7.8 – 12.1 | Price found, range from sources |
| Jetson T4000 module | 2.79 | Price found |
| Camera, cells, display | 0.89 | Price found |
| Gears, CNC joints, carbon, shells | 8 – 13 | Estimate |
| Boards, BMS, pack, sensors, cables, screws | 6 – 9 | Estimate |
| Import duty and courier | 3 – 5 | Estimate |
| Assembly, tools, test rig, safety | 2 – 4 | Estimate |
| **Total, one prototype** | **≈ 40 – 52** | Excludes builder's time |

Exchange rate used: 1 USD = ₹93. Shipping, GST and duty are not included unless noted.

## Comparison with other humanoids

| | RIKO V3 | 1X NEO | Figure 03 |
|---|---|---|---|
| Height | 172 cm | 168 cm | 173 cm |
| Mass | 48.4 kg | 30 kg | 61 kg (aggregator) |
| Walking speed | 0.5–0.7 m/s (sim) | 1.4 m/s (maker) | 1.2 m/s (aggregator) |
| Run time | 3.5 h (calc) | 4 h | 5 h |
| Degrees of freedom | 29 body + 2 hands | 75 | ~30 (aggregator) |
| Price | Prototype ≈ ₹40–52 lakh (estimate) | $20,000 or $499/month | No public price |
| Available to buy | Open source, build yourself | US 2026 | Companies and partners only |

RIKO is behind on hands, dexterity and tested software. Its advantage is that the whole design is open.

## Safety

> ⚠️ **Read this before building.** A 48 V battery can deliver very high current, and motors can move fast.

1. **Test every joint on a hanging frame first.** An emergency stop makes a standing robot fall.
2. **Keep an emergency stop within reach at all times.**
3. **Use the fuse values in the wiring workbook.** Never short the battery.
4. **Keep each motor under its temperature limit.** 60 °C is a safe working limit for a first test.
5. **Lithium cells:** ask for UN38.3 certification and genuine batch codes. Follow your country's rules for shipping and storage.
6. **Depth camera:** fails above 45 °C room temperature. Keep the room below 38 °C.
7. **Do not run a simulation-trained policy on hardware** until each joint has been tested on its own.

The MIT licence covers the design files. It does not make the robot safe.

## Known limitations

- **Not tested on real hardware.** No motor, sensor or firmware test on the robot yet.
- **Policy is simulation-only**, and turning and sideways speed are weaker than commanded.
- **Hands are bought, not designed.** Hand integration is untested.
- **Viewer:** some part descriptions are still in Hindi-English.
- **RobStride 10P manual** gives conflicting speed data. Measure your own motor.
- **Jetson T4000 price** differs by source ($1,999 launch vs $2,999 at 1000 units).
- **Internal names:** some files and folders still say `humanoid_v3`, because the scripts depend on those names.

## Roadmap

- [ ] Bench-test one RS04 joint with a hanging rig, and publish the data
- [ ] Measure the real 10P speed-torque curve and update the model
- [ ] Translate remaining viewer labels to English
- [ ] Replace vendor photos in the build guide with licensed or own photos
- [ ] Add a single-arm test rig (1 shoulder, 1 elbow, 1 wrist) as a low-cost first project
- [ ] Improve turning and sideways walking in the policy

## Contributing

Contributions are welcome: design reviews, CAD fixes, simulation tests, translations and documentation.

1. Open an issue to discuss larger changes.
2. Fork the repository and create a branch.
3. Keep changes small and explain what you tested.
4. For hardware changes, include the calculation or the test result.

## Third-party material

- Motor, hand and component names belong to their makers: RobStride, BrainCo, NVIDIA, Molicel, Orbbec, Raspberry Pi, Waveshare, Noctua, Delta and others. They are used only to identify parts.
- Product photos in the build guide are from vendor product pages and are shown for identification only. Replace them with your own photos or with licensed images before any commercial use.
- RobStride manuals and other vendor documents are not included in this repository.

## Licence

Design files, code and documentation are released under the **MIT licence**. See [LICENSE](LICENSE).

---

<div align="center">

If RIKO helps your project, a star on the repository is appreciated.

</div>
