"""copies the finished renders to ../images (trim, crop)"""
from PIL import Image; import os
O='/home/user/humanoid_v3/images/'; os.makedirs(O,exist_ok=True)
for k,n,c in (('hero','01_front',(0,1)),('back','02_back',(0,1)),('frame','03_frame',(0,1)),('walk','04_walk',(0,1)),('ghost','05_inside',(0,1)),('head','08_head_wiring_front',(0,1)),('headback','09_head_wiring_back',(0,1)),('leg','10_leg_exploded',(.27,.75)),('wave','11_wave',(0,1))):
    a=Image.open(f'/tmp/body/r_{k}.png').convert('RGB'); w,h=a.size; a.crop((round(w*c[0]),0,round(w*c[1]),h-4)).save(O+n+'.png'); print(n,Image.open(O+n+'.png').size)

# before / after sheet, air section, face
import shutil
o=Image.open('/var/tmp/v2/old/01_front.png').convert('RGB') if os.path.exists('/var/tmp/v2/old/01_front.png') else None; F_=[Image.open(f'/tmp/body/r_{k}.png').convert('RGB') for k in('hero','back')]
if o:
    p=Image.open('/var/tmp/v2/old/02_back.png').convert('RGB'); H=1500; L=[a.crop((int(a.width*.17),0,int(a.width*.83),a.height)) for a in(o,p,*F_)]; L=[a.resize((round(a.width*H/a.height),H),Image.LANCZOS) for a in L]; W=sum(a.width for a in L)+24; b=Image.new('RGB',(W,H),(255,255,255)); x=0
    for i,a in enumerate(L): b.paste(a,(x,0)); x+=a.width+(24 if i==1 else 0)
    b.save(O+'00_before_after.png'); print('00_before_after',b.size)
shutil.copy('/tmp/body/r_air.png',O+'12_airflow.png'); f=[Image.open(f'/tmp/body/r_{k}.png').convert('RGB') for k in('face','face34')]; b=Image.new('RGB',(f[0].width*2,f[0].height)); [b.paste(a,(i*a.width,0)) for i,a in enumerate(f)]; b.save(O+'13_face.png'); print('13_face',b.size)
