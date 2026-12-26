# RIKO: open source 172 cm humanoid robot

RIKO is an open source design for a 172 cm, 48.4 kg humanoid robot with 29 body joints, two dexterous hands, a Jetson T4000 computer and a 936 Wh battery.

**Status: design and simulation only.** The physical robot has not been built or tested. The walking policy was trained and tested in simulation only.

## Start here

- **Build guide (English, PDF):** [docs/RIKO_Build_Guide.pdf](docs/RIKO_Build_Guide.pdf). Covers every component: what it does, what is inside, price, where to buy, and India availability.
- **3D viewer:** open [viewer/RIKO_viewer.html](viewer/RIKO_viewer.html) in Chrome or Edge. It works offline.
- **Wiring and parts:** [hardware/wiring/Humanoid_V3_wiring_and_parts.xlsx](hardware/wiring/Humanoid_V3_wiring_and_parts.xlsx) (7 sheets, including the 668-screw list).
- **Wiring diagram:** [hardware/wiring/Humanoid_V3_wiring_diagram.pdf](hardware/wiring/Humanoid_V3_wiring_diagram.pdf).

## Key numbers

| Item | Value |
|---|---|
| Height × width × depth | 1723 × 478 × 320 mm |
| Mass | 48.42 kg (calculated from CAD) |
| Body joints | 29 (RS04 ×6, RS03 ×4, 10P ×11, RS00 ×5, RS05 ×3) |
| Hands | 2 × BrainCo Revo 2 Pro (bought) |
| Computer | NVIDIA Jetson T4000 |
| Battery | 13S4P, 52 × Molicel P50B, 936 Wh |
| Screws | 668 |
| Wires | 152 wires, 44.8 m |
| Simulation walk | 0.5 m/s and 0.7 m/s; 115/115 test lines passed |
| Estimated cost of one prototype | ₹40–52 lakh (see guide, chapter 12) |

## Folder layout

```
docs/          Build guide (PDF) and engineering spec (PDF)
hardware/      CAD (2D DXF, STEP), wiring workbook and diagram, MuJoCo model
viewer/        3D viewer (single HTML file)
renders/       CAD renders
training/      Walking policy, training code, simulation tasks, ROS 2 code, laptop guide
source/        Python scripts that generate the CAD and drawings
```

## Getting started

1. Read the build guide, especially chapter 13 (safety and status).
2. Open the viewer to understand the layout.
3. To run the walking simulation, follow `training/LAPTOP_GUIDE.md`. It needs Python and MuJoCo.
4. To buy parts, use chapter 14 of the guide.

**Do not power the robot or a motor before you have tested one joint on a hanging frame with an emergency stop in reach.** A standing robot falls when the emergency stop is pressed.

## Known limitations

- Nothing has been tested on the real robot: no motor, sensor or firmware test on hardware yet.
- The policy is trained in simulation. Turning and sideways speed are weaker than commanded (see guide, chapter 11).
- Some part descriptions inside the 3D viewer are still in Hindi-English.
- The RobStride 10P manual gives conflicting speed data. Measure your own motor.
- The Jetson T4000 price differs by source ($1,999 launch, $2,999 at 1000 units). Check before ordering.
- Some internal file and folder names still say `humanoid_v3`, because the scripts depend on them.

## Third-party material

- Motor, hand and component names belong to their makers (RobStride, BrainCo, NVIDIA, Molicel, Orbbec and others). They are used to identify parts only.
- Product photos in the build guide are from vendor pages. Replace them with your own photos or with licensed images before any commercial use.

## Licence

MIT. See [LICENSE](LICENSE).
