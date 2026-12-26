"""drop old covers and every v2_ part before a rebuild"""
import json,sys
R=json.load(open('/tmp/body/reg.json')); k=sys.argv[1] if len(sys.argv)>1 else 'v2_'
OLD=('camera_bezel','lidar_bay','exhaust_louvre','battery_handle')
R=[r for r in R if not r['name'].startswith(k) and not (r['group']=='cover' and r['name'].startswith('cover_')) and r['name'] not in OLD]; json.dump(R,open('/tmp/body/reg.json','w'),indent=0); print(len(R),'parts kept')
