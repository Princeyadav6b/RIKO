"""V3 pelvis + chest: slim waist column (10P motor), CFRP plates, 13S4P P50B pack, Jetson T4000 on a finned cold wall. No LiDAR."""
from lib import *
hx,hy,hz=HIP
AL=dict(metal=.75,rough=.42)
CF=dict(rho=1.55,metal=0.,rough=.34)
def tube(r,ri,z0,z1,x=0,y=30): return W('XY').workplane(offset=z0).center(x,y).circle(r).circle(ri).extrude(z1-z0)
# ================= PELVIS =================
c=bx(-hx,hx,hy-36,hy+36,967,972)
for y in(hy-36,hy+32): c=c.union(bx(-hx,hx,y,y+4,967,996))
for x in(-40,36): c=c.union(bx(x,x+4,hy-36,hy+36,967,996))
for s in(1,-1): c=c.union(cyl(57.2,(s*hx,hy,952.4),(0,0,1),35))
c=c.union(tube(33,29,967,1086)).union(tube(37,29,1080,1085.5)).union(tube(35,29,1085,1094.5)).union(cyl(34.9,(0,30,1089.5),(0,0,1),5.))
for s in(1,-1): c=c.cut(cyl(48.05,(s*hx,hy,948),(0,0,1),12.7)).cut(cyl(40.6,(s*hx,hy,949),(0,0,1),40)).cut(cyl(54.3,(s*hx,hy,966.8),(0,0,1),60))
c=c.cut(cyl(29,(0,30,973),(0,0,1),116.5)).cut(cyl(17.8,(0,30,1080),(0,0,1),30))                       # motor bore, cap 1089.5-1094.5
for a in(0,90,180,270):
    pl=cq.Plane(origin=(0,30,1040),normal=(math.cos(math.radians(a)),math.sin(math.radians(a)),0),xDir=(-math.sin(math.radians(a)),math.cos(math.radians(a)),0))
    c=c.cut(W(pl).rect(26,64).extrude(60).edges('|Z').fillet(.1) if False else W(pl).rect(27,66).extrude(60))
c=c.cut(bx(-26,26,8,52,960,975).edges('|Z').fillet(10))
for s in(1,-1):
    for a in range(12):
        q=(s*hx+55.8*math.cos(math.radians(30*a+15)),hy+55.8*math.sin(math.radians(30*a+15))); 
        if abs(q[0])>44: c=c.cut(W(cq.Plane(origin=(s*hx,hy,979),normal=(math.cos(math.radians(30*a+15)),math.sin(math.radians(30*a+15)),0),xDir=(-math.sin(math.radians(30*a+15)),math.cos(math.radians(30*a+15)),0))).workplane(offset=50).rect(19,11).extrude(12)) 
add('pelvis_frame',c,'pelvis','frame',ALU,**AL)
WZ=1091.
put_motor('waist_yaw','10P',(0,30,WZ),(0,0,1),(0,1,0),'pelvis','torso',mirror=False)
add('bearing_waist',tube(43,35,1085.6,1093.6),'torso','frame',STEEL,mass=135,metal=1.,rough=.25)        # crossed roller 70x86x8
add('imu_pelvis',[bx(-19,19,68.5,70.3,970,1002),bx(-6,6,70.3,72.3,980,992)],'pelvis','sensor',PCB,rho=1.9)
wh=tube(56,17,1095.6,1100).union(tube(47.4,43.05,1084,1096)).union(cyl(16.6,(0,30,WZ+.2),(0,0,1),8.6)).cut(W('XY').workplane(offset=1080).center(0,30).polarArray(13.5,30,360,6).circle(2.25).extrude(40)).cut(cyl(6,(0,30,1080),(0,0,1),40))
wh=wh.cut(W('XY').workplane(offset=1097.8).center(0,30).circle(41).circle(20).extrude(9)).cut(W('XY').workplane(offset=1090).center(0,30).polarArray(51.5,22.5,360,8).circle(2.25).extrude(20))
add('waist_hub',wh,'torso','frame',ALU,**AL)
# ================= CHEST FRAME =================
SL=108.; SX=124.                    # lower box half width (inside), shoulder plate inner face
b=bx(-SL,SL,-46,126,1100,1107).edges('|Z').fillet(26)
b=b.union(bx(-SL,SL,30,100,1100,1107))
for s_ in(1,-1): b=b.cut(bx(*sorted((s_*62,s_*90)),5,46,1090,1112).edges('|Z').fillet(6)).cut(bx(*sorted((s_*80,s_*102)),-39,-6,1090,1112).edges('|Z').fillet(7))      # air inlets (wet side) / cable grommets (dry side)
b=b.cut(W('XY').workplane(offset=1090).center(0,30).polarArray(13.5,30,360,6).circle(4.6).extrude(30)).cut(cyl(9,(0,30,1090),(0,0,1),40)).cut(W('XY').workplane(offset=1090).center(0,30).polarArray(51.5,22.5,360,8).circle(2.25).extrude(30))
for x0,x1 in((-52,-8),(8,52)): b=b.cut(bx(x0,x1,88,114,1090,1112).edges('|Z').fillet(8))
b=b.cut(comp(*[cyl(2.25,(s*103,y,1095),(0,0,1),20) for s in(1,-1) for y in(-2,54,94)]))
add('chest_base_plate',b,'torso','frame',CFP,**CF)
rails=[bx(*sorted((s*98,s*SL)),y0,y1,1091,1100).cut(comp(*[cyl(1.65,(s*103,y,1089),(0,0,1),14) for y in(-2,54,94)]+[cyl(1.65,(s*(SL+1),y,1095.5),(-s,0,0),8) for y in(-12,64,92)])) for s in(1,-1) for y0,y1 in((-20,8),(46,102))]
add('chest_base_rails',rails,'torso','frame',ALU,**AL)
def side(s):
    x=SL if s>0 else -SL-5
    a=bx(x,x+5,-42,122,1091,1304).edges('|X').fillet(8).cut(W('YZ',origin=(x-1,0,0)).polyline([(100,1085),(100,1091),(126,1123),(140,1123),(140,1085)]).close().extrude(8)).cut(W('YZ',origin=(x-1,0,0)).polyline([(-30,1085),(-30,1091),(-46,1105),(-60,1105),(-60,1085)]).close().extrude(8))
    for y,z,w,h in((-14,1150,40,60),(-14,1246,40,92),(27,1136,36,46),(27,1236,32,112),(80,1156,46,48),(80,1246,46,92)): a=a.cut(W('YZ',origin=(x-1,0,0)).center(y,z).rect(w,h).extrude(8).edges('|X').fillet(9))
    o=x+(5 if s>0 else 0); return a.cut(comp(*[csk((o,y,1095.5),(-s,0,0),5,1.7,3.3) for y in(-12,64,92)]+[csk((o,y,1300),(-s if False else -s,0,0),5,1.7,3.3) for y in(-34,20,64,106)]))
add('chest_side_plate_L',side(1),'torso','frame',CFP,**CF); add('chest_side_plate_R',side(-1),'torso','frame',CFP,**CF)
def shp(s):
    x=SX if s>0 else -SX-6
    a=W('YZ',origin=(x,0,0)).polyline([(-42,1296),(114,1296),(114,1322),(98,1372),(98,1440),(74,1465),(-4,1465),(-31,1440),(-31,1372),(-42,1330)]).close().extrude(6)
    a=a.cut(cyl(37,(x-1,35,1415),(1,0,0),10)).cut(bx(x-1,x+7,67,112,1436,1480).edges('|X').fillet(5))
    for y,w,zc,hh in((-10,38,1335,34),(36,44,1338,41),(82,38,1335,34)): a=a.cut(W('YZ',origin=(x-1,0,0)).center(y,zc).rect(w,hh).extrude(8).edges('|X').fillet(8))
    a=a.union(bx(*sorted((s*113.1,s*SX)),-42,114,1296,1304).cut(bx(*sorted((s*113,s*(SX-5))),-26,12,1290,1310)).cut(bx(*sorted((s*113,s*(SX-5))),28,56,1290,1310)).cut(bx(*sorted((s*113,s*(SX-5))),72,98,1290,1310)))
    a=a.cut(comp(*[cyl(1.25,(s*113,y,1300),(s,0,0),12) for y in(-34,20,64,106)]+[cyl(1.65,(s*118.5,y,1294),(0,0,1),12) for y in(-34,20,64,106)]))
    return a.cut(W('YZ',origin=(x-1,0,0)).center(35,1415).polarArray(49,22.5,360,8).circle(2.25).extrude(8)).cut(comp(*[cyl(1.65,(s*(SX-1),y,1395.5),(s,0,0),8) for y in(-25,94.5)]))
add('chest_shoulder_plate_L',shp(1),'torso','frame',ALU,**AL); add('chest_shoulder_plate_R',shp(-1),'torso','frame',ALU,**AL)
FT=((55,-22),(55,-6),(55,92.8))
mp_=bx(-SX,SX,-44,112,1304,1309).edges('|Z').fillet(6)
for s in(1,-1):
    mp_=mp_.cut(bx(*sorted((s*1.5,s*92)),8,46,1300,1312).cut(bx(*sorted((s*24.7,s*35.8)),7,17.8,1290,1320)).cut(bx(*sorted((s*89.8,s*102)),7,17.8,1290,1320))).cut(comp(*[cyl(2.25,(s*66+a,48+c_,1300),(0,0,1),12) for a in(-35.75,35.75) for c_ in(-35.75,35.75)])).cut(comp(*[cyl(1.7,(s*118.5,y,1300),(0,0,1),12) for y in(-34,20,64,106)])).cut(comp(*[cyl(2.25,(s*a,c_,1300),(0,0,1),12) for a,c_ in FT])).cut(bx(*sorted((s*84,s*110)),-33,-3,1300,1312).edges('|Z').fillet(6))
    mp_=mp_.cut(bx(*sorted((s*8,s*42)),-36,-8,1300,1312).edges('|Z').fillet(8)).cut(bx(*sorted((s*8,s*44)),92,106,1300,1312).edges('|Z').fillet(5))
add('chest_mid_plate',mp_,'torso','frame',CFP,**CF)
TX=66.
tp=bx(-TX,TX,-30,99.5,1392,1398).edges('|Z').fillet(6).union(bx(-TX,-TX+5,-30,99.5,1309,1392)).union(bx(TX-5,TX,-30,99.5,1309,1392))
for s in(1,-1):
    tp=tp.cut(W('YZ',origin=(s*TX-8,0,0)).center(34,1368).rect(100,30).extrude(16).edges('|X').fillet(9))
    for y in(-30,89.5): tp=tp.union(bx(*sorted((s*(TX-6),s*SX)),y,y+10,1392,1399))                 # shoulder tie bars, in front of and behind the shoulder motor
    tp=tp.cut(bx(*sorted((s*30,s*58)),-22,36,1385,1402).edges('|Z').fillet(8)).cut(bx(*sorted((s*32,s*58)),46,82,1385,1402).edges('|Z').fillet(8))
tp=tp.cut(bx(-88,88,5.6,89.4,1300,1346))
for s in(1,-1): tp=tp.union(bx(*sorted((s*46,s*TX)),-30,5.5,1309,1315)).union(bx(*sorted((s*46,s*TX)),89.6,96.4,1309,1315))
tp=tp.cut(comp(*[cyl(1.65,(s*a,c_,1308),(0,0,1),9) for s in(1,-1) for a,c_ in FT]+[cyl(1.25,(s*(SX+.5),y,1395.5),(-s,0,0),12) for s in(1,-1) for y in(-25,94.5)]))
tp=tp.cut(cyl(18.5,(0,4,1380),(0,0,1),30)).cut(W('XY').workplane(offset=1385).center(0,4).polarArray(20.8,22.5,360,8).circle(1.7).extrude(30)).cut(bx(-24,24,57,84,1385,1402).edges('|Z').fillet(9))
add('chest_top_frame',tp,'torso','frame',ALU,**AL)
add('bolts_shoulder',bolts(ring_pts((SX+6,35,1415),(1,0,0),(0,1,0),49,8,22.6),(1,0,0))+bolts(ring_pts((-SX-6,35,1415),(-1,0,0),(0,1,0),49,8,22.6),(-1,0,0)),'torso','frame',ALU,metal=.8,rough=.4)
# ================= BATTERY 13S4P, nested rows =================
BX,BY0,BY1,BZ0,BZ1=94,50,130,1112,1296
case=bx(-BX,BX,BY0,BY1,BZ0,BZ1).edges('|Y').fillet(12).cut(bx(-BX+2,BX-2,BY0+2,BY1-2,BZ0+2,BZ1-2).edges('|Y').fillet(10))
add('battery_case',case,'torso','power',(.045,.048,.052),rho=1.45,rough=.5)
cells=[]; ROW=[8,7,8,7,8,7,7]; RZ=[1126.5+19.45*j for j in range(7)]
for j,n in enumerate(ROW):
    st=0. if (n==8 or j==5) else 0.; xs=[(i-(n-1)/2)*22.4+(11.2 if j==6 and False else 0) for i in range(n)]
    if j==6: xs=[x+11.2 for x in xs]
    cells+=[val(cyl(10.78,(x,55,RZ[j]),(0,1,0),70.15)) for x in xs]
assert len(cells)==52
add('battery_cells_52x_P50B',cells,'torso','power',CELL,mass=52*70.,rough=.35)
add('battery_bms_13S',[bx(-60,40,62,66,1262,1292),bx(-50,-20,66,74,1267,1287),bx(-10,30,66,78,1267,1287)],'torso','power',PCBB,rho=2.2)
add('battery_busbars',[bx(-86,86,BY0+3.2,BY0+4.4,RZ[j]+7,RZ[j]+12) for j in range(6)]+[bx(-86,86,126.2,127.4,RZ[j]+7,RZ[j]+12) for j in range(6)],'torso','power',COP,rho=8.9,metal=1.,rough=.3)
add('battery_connector_AS150',[bx(94.1,107,BY0+6,BY0+36,1258,1290),cyl(5,(100,BY0-6,1266),(0,1,0),12),cyl(5,(100,BY0-6,1282),(0,1,0),12)],'torso','power',ORG,rho=1.2)
# ================= COLD WALL + AIR DUCT (wet side) =================
CX=92.
cp=bx(-CX,CX,2,6.5,1112,1300).cut(bx(-CX+6,CX-6,4.2,8,1118,1156)); NF=54; PIT=(2*CX-4)/(NF-1)
fins=[bx(-CX+2+i*PIT-.25,-CX+2+i*PIT+.25,6,44,1160,1296) for i in range(NF)]
add('cold_wall_heatsink',W(obj=val(cp).fuse(*[val(f) for f in fins])),'torso','thermal',(.16,.17,.18),metal=.8,rough=.4)
add('duct_back_wall',bx(-CX,CX,46,47.4,1107,1300),'torso','thermal',DARK,rho=1.2)
dw=bx(-CX,CX,1.5,49.4,1300,1304).cut(bx(-CX+2,CX-2,7,46,1299,1305))
for s_ in(1,-1): dw=dw.union(bx(*sorted((s_*(CX-1.2),s_*CX)),7,46,1160,1300))
add('duct_seal_frame',dw,'torso','thermal',DARK,rho=.6)
bk=[]
for s_ in(1,-1):
    q=bx(*sorted((s_*CX,s_*SL)),3,5.,1107,1304).cut(cyl(5,(s_*100,0,1122),(0,1,0),10))
    if s_>0: q=q.cut(bx(93,107,0,10,1240,1293).edges('|Y').fillet(5))
    else: q=q.cut(bx(-107,-93,0,10,1262,1293).edges('|Y').fillet(5))
    bk.append(q)
bk.append(bx(-CX,CX,2.5,6.5,1107,1112)); add('duct_bulkheads',bk,'torso','thermal',DARK,rho=1.2)
FX_=66.; ZF=1319.; dZ=-1.
def prof(e,x0,x1): return W('YZ',origin=(x0,0,0)).polyline([(7.2-e,1300 if not e else 1309),(7.2-e,1355.4+e*.4),(23.6-e*.4,1378.8+e),(98 if e else 112,1378.8+e),(98 if e else 112,1300 if not e else 1309)]).close().extrude(x1-x0)
def lobe(e): return prof(e,-59.4-e,59.4+e).union(bx(-60-e,60+e,76,98 if e else 112,1309 if e else 1300,1378.8+e)).union(bx(-107-e,107+e,7.2-e,89.2+e,1309 if e else 1300,1360.6+e)).cut(bx(-25+e,25-e,0,59-e,1320 if e else 1290,1400))
hd=lobe(1.2).cut(lobe(0)); fr=bx(-107.2,107.2,6.4,89.8,1309,1319)
for s_ in(1,-1): fr=fr.cut(bx(*sorted((s_*(FX_-38),s_*(FX_+38))),10,86,1300,1330))
sc=[(s_*FX_+a,48+c_) for s_ in(1,-1) for a in(-35.75,35.75) for c_ in(-35.75,35.75)]
fr=fr.union(comp(*[cyl(5,(x_,y_,1309),(0,0,1),10) for x_,y_ in sc])).cut(comp(*[cyl(2.15,(x_,y_,1305),(0,0,1),30) for x_,y_ in sc]))
hd=hd.union(fr).cut(tp).cut(comp(*[bx(*sorted((s_*45.6,s_*66.4)),89.2,96.8,1308,1315.4).val() for s_ in(1,-1)]))
add('duct_fan_hood',[q for q in val(hd).Solids() if q.Volume()>100],'torso','thermal',DARK,rho=1.2,rough=.6)
def fan80(cx,cy,z):
    f=W('XY').workplane(offset=z).center(cx,cy).rect(80,80).extrude(25).edges('|Z').fillet(4).cut(cyl(38,(cx,cy,z-1),(0,0,1),27)).union(cyl(17,(cx,cy,z+18),(0,0,1),6))
    for a in(45,135): f=f.union(W('XY').workplane(offset=z+19).center(cx,cy).transformed(rotate=(0,0,a)).rect(80,4).extrude(4))
    r=cyl(16,(cx,cy,z+2),(0,0,1),15)
    for k in range(7):
        a=math.radians(k*360/7); r=r.union(W(cq.Plane(origin=(cx+26*math.cos(a),cy+26*math.sin(a),z+10),normal=(math.cos(a),math.sin(a),0),xDir=(-math.sin(a),math.cos(a),0))).transformed(rotate=(0,0,32)).rect(17,1.4).extrude(22,both=True).intersect(cyl(36.5,(cx,cy,z),(0,0,1),25)))
    return f,r
for i,x in enumerate((-66,66)):
    f,r=fan80(x,48,1319); add('fan_body_80_%d'%(i+1),f,'torso','thermal',BLK,mass=95,rough=.6); add('fan_body_rotor_%d'%(i+1),r,'torso','thermal',GRY,mass=35)
# ================= ELECTRONICS (dry side, y<2) =================
add('jetson_carrier',[bx(-88,18,-11,-9.4,1188,1298),bx(-84,-70,-26,-11,1192,1216),bx(-66,-48,-24,-11,1190,1208),bx(-44,-26,-24,-11,1190,1208),bx(-22,-4,-22,-11,1190,1206),bx(0,14,-22,-11,1192,1212)],'torso','compute',PCB,rho=1.9)
add('jetson_T4000_64GB',[bx(-84,16,-9.2,-2,1206,1293),bx(-84,16,-2,1.9,1206,1293)],'torso','compute',(.10,.105,.11),mass=330,metal=.7,rough=.4)
dc=[bx(21,86,-2.2,-.6,1188,1298)]+[bx(x,x+30.5,-14.6,-2.2,z,z+36.8) for x in(22,54.5) for z in(1256,1212)]+[cyl(6,(x,-2.2,1200),(0,-1,0),16) for x in(28,41,54,67,79)]
add('dcdc_board_24V_12V_5V',dc,'torso','power',(.09,.012,.012),rho=2.3)
add('dcdc_thermal_pads',bx(23,84,-.6,2,1210,1294),'torso','thermal',GRY,rho=2.5)
pd=[bx(-78,78,-3,-1,1112,1182),bx(-76,-40,-42,-3,1118,1176),bx(-37,-20,-30,-3,1118,1176)]             # board, main contactor, main fuse
pd+=[bx(-17+i*10.4,-9.4+i*10.4,-20,-3,1150,1176) for i in range(9)]+[cyl(8.5,(x,-3,1130),(0,-1,0),32) for x in(-6,13,32,51,69)]
add('power_distribution_48V',pd,'torso','power',(.09,.012,.012),rho=1.9)
add('brake_resistor_100W',bx(-50,50,8.5,28,1108,1119).edges('|X').fillet(3),'torso','power',GOLD,rho=2.4,metal=.8)
add('motion_controller_3xH723',[bx(-88,88,-52,-50.4,1187,1284)]+[bx(x,x+14,-54,-52,1240,1254) for x in(-55,-7,41)]+[bx(-84+i*19.5,-71+i*19.5,-62,-52,1266,1282) for i in range(9)]+[bx(-84,-64,-62,-52,1196,1212)],'torso','compute',PCBB,rho=1.9)
add('board_standoffs',[cyl(2.5,(x,-50.4,z),(0,1,0),52) for x in(-90,90) for z in(1194,1280)],'torso','frame',STEEL,rho=2.7,metal=1.)
add('ethernet_switch_5port',[bx(-58,-4,-26,-24.4,1318,1366),bx(-56,-10,-24.4,-10,1320,1336)],'torso','compute',PCB,rho=1.9)
add('wifi_6E_5G_board',[bx(4,58,-26,-24.4,1318,1366),bx(8,36,-24.4,-20,1322,1362),bx(39,55,-24.4,-19,1324,1342)],'torso','compute',PCB,rho=1.9)
add('board_bracket_top',bx(-59,59,-28.6,-26.2,1316,1319).union(bx(-60.6,-55,-28.6,-26.2,1316,1366)).union(bx(55,60.6,-28.6,-26.2,1316,1366)),'torso','frame',ALU,rho=2.75,**AL)
add('antennas',[cyl(4.5,(x,105,1374),(0,0,1),38) for x in(-108,108)],'torso','compute',BLK,rho=1.2)
add('estop_button',[cyl(16,(-100,130,1346),(0,1,0),9),cyl(11,(-100,104,1346),(0,1,0),26)],'torso','power',RED,rho=1.4,rough=.35)
add('power_switch_charge_port',[cyl(8,(100,106,1360),(0,1,0),24),cyl(13,(100,102,1332),(0,1,0),28)],'torso','power',BLK,rho=1.6)
# ================= NECK (yaw RS05 + pitch RS00) =================
PZ=1438.; PY=0.
put_motor('neck_yaw','RS05',(0,4,1393.5),(0,0,1),(0,1,0),'torso','neck_yaw',mirror=False)
put_motor('neck_pitch','RS00',(27,PY,PZ),(1,0,0),(0,1,0),'neck_yaw','head',mirror=False)
nb=cyl(17,(0,4,1393.8),(0,0,1),9).union(cyl(26,(0,4,1400.6),(0,0,1),5)).union(cyl(31,(-20,PY,PZ),(1,0,0),24,28.9)).union(bx(-20,4,-22,22,1405,1420).cut(cyl(28.9,(-30,PY,PZ),(1,0,0),60))).union(cyl(31,(9.5,PY,PZ),(1,0,0),16,29.)).union(cyl(31,(25.5,PY,PZ),(1,0,0),2.8,22.3)).union(bx(4,28.3,-14,14,1405,1412).cut(cyl(28.9,(-30,PY,PZ),(1,0,0),70)))
add('neck_yaw_bracket',nb,'neck_yaw','frame',ALU,**AL)
hf=bx(-34,35.4,-34,38,1469.4,1474.4).edges('|Z').fillet(10).cut(cyl(16,(0,-4,1460),(0,0,1),30)).cut(bx(-18,18,16,33,1460,1480).edges('|Z').fillet(8)).cut(W('XY').workplane(offset=1460).center(0,2).rect(56,58,forConstruction=True).vertices().circle(1.65).extrude(30))
hf=hf.union(cyl(20.8,(27.3,PY,PZ),(1,0,0),3)).union(cyl(21,(29.4,PY,PZ),(1,0,0),5)).union(bx(29.4,34.4,-15,20,PZ,1472)).union(cyl(17,(-34,PY,PZ),(1,0,0),5)).union(bx(-34,-29,-15,15,PZ,1472)).union(cyl(8,(-29,PY,PZ),(1,0,0),4.4))
add('neck_head_fork',hf,'head','frame',ALU,**AL)
save()
