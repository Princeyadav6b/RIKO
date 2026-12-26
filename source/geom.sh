# V3 geometry, in the only order that works (legs.py starts a new parts list)
set -e -o pipefail; ulimit -v 6000000; export MPLCONFIGDIR=/tmp/mpl; mkdir -p /tmp/body/q /tmp/body/m /tmp/body/w
for f in legs torso arms hand3 head3 torso3 legs3 arms3; do echo "== $f"; timeout 300 python3 $f.py | tail -2; done
python3 kin.py >/dev/null; [ "$1" = nodrill ] || python3 drill.py | tail -90; python3 tess.py
