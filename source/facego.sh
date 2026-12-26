set -e; rm -f /tmp/body/face2_done; python3 reset.py v2_face >/dev/null; python3 head.py | tail -1; python3 weather.py | tail -1; python3 face2.py | grep -v caps
python3 tess.py v2_face head_mask head_touch_f head_thermal head_eyelid head_lid
for k in face face34; do python3 render.py $k ${1:-.6} | tail -1; done
python3 -c "
from PIL import Image
a=[Image.open(f'/tmp/body/r_{k}.png') for k in('face','face34')]; o=Image.new('RGB',(a[0].width*2,a[0].height)); o.paste(a[0],(0,0)); o.paste(a[1],(a[0].width,0)); o.save('/var/tmp/v2/f1.png')"
