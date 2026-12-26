# geometry + wires + all checks in one go (about 15 min) -> /var/tmp/v3/chk.log
cd "$(dirname "$0")"; export MPLCONFIGDIR=/tmp/mpl; [ "$1" = nogeom ] || bash geom.sh || exit 1
python3 harness_head.py; python3 harness_body.py; python3 wclash.py; python3 crosslink.py; python3 motion.py; python3 wflex.py check > /var/tmp/v3/wflex.txt; python3 coll.py 15; echo CHK_DONE
