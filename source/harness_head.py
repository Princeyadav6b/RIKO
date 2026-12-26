from router import *; from lib import *; import time
from harness_body import COLR, SP as SPB
H0=HEAD0; reg=json.load(open('/tmp/body/reg.json')); parts=[r['name'] for r in reg if r.get('head') or r['link'] in('head',)]
SP=dict(SPB); SP.update({'HDMI':(3.2,'HDMI 2.0 micro-coax, thin'),'JST3':(2.2,'3-core 24 AWG (5V, GND, data), JST-EH'),'JST3P':(2.6,'3-core 22 AWG (12V, GND, data), JST-EH'),'MIPI':(2.6,'micro-coax bundle, MIPI CSI-2 2-lane + I2C'),'USBC':(3.8,'USB 3.2 Gen1, thin flex'),'USB2':(2.8,'USB 2.0 shielded'),'I2C':(2.0,'4-core 30 AWG (3V3, GND, SDA, SCL)'),'I2S':(2.2,'5-core 30 AWG (3V3, GND, BCLK, LRCLK, DOUT)'),'TCH':(1.2,'32 AWG micro-coax'),'AUD':(2.0,'2-core 26 AWG'),'FAN':(1.8,'4-core 28 AWG'),'FAN2':(1.4,'2-core 28 AWG')})
W_=[]
def wire(n,a,b,sig,sp,g,via=()): W_.append((n,a,b,sig,sp,g,via))
P=lambda x,y,z,d=None,l='head':(((x,y,z),d),l)
UP,DN,FR,BK,LF,RT=(0,0,1),(0,0,-1),(0,-1,0),(0,1,0),(1,0,0),(-1,0,0)
HUB=lambda i:P(-28.5+14*i,37.4,1602.6,UP)
def build(G):
    g='Head power'
    wire('Neck 24V+ to head power board',P(-10,24,1471,UP),P(-24,37,1489,DN),'24V+','16AWG',g); wire('Neck 0V to head power board',P(0,24,1471,UP),P(-12,37,1489,DN),'0V','16AWG',g)
    wire('USB hub 5V',P(6,38,1541,UP),P(-20,36,1555,DN),'5V+','FAN2',g); wire('Display 5V',P(-4,38,1541,UP),P(-18,-66.4,1563,BK),'5V+','AUD',g)
    for s,t,x in((1,'left',26),(-1,'right',-28)): wire(f'Ear light {t} 5V',P(s*72,62.5,1604,(-s,0,0)),P(x,38,1541,UP),'5V+','FAN2',g)
    wire('Head fan 5V + PWM',P(16,38,1541,UP),P(18,63,1634,FR),'5V+','FAN',g)
    g='Head data'
    wire('Neck USB3 to USB hub',P(10,24,1471,UP),P(24,36,1555,DN),'USB','USBC',g); wire('Display HDMI from Pi Zero 2W',P(14,36.4,1617.4,DN),P(14,-69.4,1604,BK),'HDMI','HDMI',g); wire('Pi Zero 2W USB to hub',P(-2,36.4,1617.4,DN),HUB(2),'USB','USB2',g)
    g='Head sensors'
    for s,t,i in((1,'left',4),(-1,'right',0)): wire(f'Wide camera {t} (USB2)',P(s*54,-48.6,1612,BK),HUB(i),'USB','USB2',g)
    wire('Depth camera Gemini 335 (USB3)',P(30,-31.4,1677.5,BK),HUB(3),'USB','USBC',g); wire('Mic array XVF3800 (USB)',P(-6,30.6,1689.4,BK),HUB(1),'USB','USB2',g)
    wire('Speaker',P(6,30.6,1689.4,BK),P(0,-42.6,1509,BK),'AUDIO','AUD',g); wire('Head IMU BNO086 (I2C)',P(6,-27.4,1672,BK),P(24,36.4,1649,UP),'SIG','I2C',g)
if __name__=='__main__':
    t0=time.time(); G=Grid((-82,-106,1464),(82,100,1726),1.3,parts); build(G); out=[]; bad=0
    order=sorted(range(len(W_)),key=lambda i:-SP[W_[i][4]][0])
    for i in order:
        name,(a,la),(b,lb),sig,spec,grp,via=W_[i]; r=SP[spec][0]/2; q=G.route(a,b,r,via,far=1.6,hug=3.,clear=.72)
        if q is None: print('FAIL',name); bad+=1; continue
        p,L,sn,sh=q
        if sn>7 or sh<1: print('note',name,'snap %.0f shrink %.1f'%(sn,sh))
        out.append(dict(id=1000+i,name=name,sig=sig,spec=SP[spec][1],od=2*r,color=COLR[sig],group=grp,la=la,lb=lb,L=round(float(L)),pts=np.round(p,2).tolist(),head=1))
    out.sort(key=lambda w:w['id']); json.dump(out,open('/tmp/body/wires_head.json','w')); print(len(out),'wires, m',round(sum(w['L'] for w in out)/1000,2),'failed',bad,'t',round(time.time()-t0,1))
