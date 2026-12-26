# Contributing to RIKO

## Status
RIKO is a design and simulation project. The physical robot has not been built or tested.
Please do not claim hardware results in issues or pull requests unless you have test data.

## Setup
- Python 3.10 to 3.12.
- `pip install -r source/requirements.txt` for CAD and drawings (cadquery needs OCP; conda-forge is easier on Windows).
- `pip install -r training/requirements.txt` for simulation and training (GPU needed for PPO training).

## Tests
```
pip install pytest
pytest -q tests/
```
The tests check that files parse, that build scripts only call files that exist, and that the viewer has no leftover Hinglish labels. They do not run the CAD build or training.

## Known limits of the rebuild (read before running `source/build_all.sh`)
- Several scripts still use absolute paths under `/home/user/humanoid_v3/`, `/tmp/body`, `/tmp/head`, `/tmp/web` and `/var/tmp/v3`. Change them to your own folders before running. Making these configurable is an open task.
- `viewer/RIKO_viewer.html` is a built file. Its build (`source/viewer/build.sh`) needs `/tmp/web` (three.js, esbuild) and `/tmp/body`. Text fixes were applied to the built file directly; rebuild it when those inputs exist.
- The firmware for the STM32 motion board is not in this repo yet.

## Style
- Keep comments and labels in English.
- Use clear variable names in new code, and add a short docstring to new modules.

## Licence
By contributing you agree that your contribution is released under the MIT licence in `LICENSE`.
