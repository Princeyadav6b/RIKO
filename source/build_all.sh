# full rebuild of V3: CAD -> covers -> harness -> checks -> simulation -> tables -> drawings -> STEP -> viewer (about 40 min, 2 GB RAM). Needs /tmp/head from the Head V1 build (viewer materials).
# pictures and PDF are separate: render.py <shot>, airsection.py, images.py, annot.py, spec.py
cd "$(dirname "$0")"; export MPLCONFIGDIR=/tmp/mpl; mkdir -p /tmp/body/q /tmp/body/m /tmp/body/w /var/tmp/v3; rm -f /tmp/body/reg.json /tmp/body/m/*.npz /tmp/body/q/*.brep
bash chk.sh; python3 sim.py > /var/tmp/v3/sim.txt; grep "^==\|mass" /var/tmp/v3/sim.txt; python3 thermal_body.py > /tmp/body/thermal.txt; python3 gears.py | tail -4
python3 tables.py; python3 xlcache.py /home/user/humanoid_v3/Humanoid_V3_wiring_and_parts.xlsx; python3 diagram.py; python3 dwg.py
for m in wires modules full; do python3 step.py $m; done
bash viewer/build.sh; echo BUILD_FINISHED
