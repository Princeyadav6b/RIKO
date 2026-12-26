from skinlib import *
def grid2(keys,nu=132,nv=52,smooth=1.3):
    """rows (z, y centre front, y centre back, half width, front depth, back depth, front exp, back exp); straight flanks between the two centres; rows follow the arc length of the side profile"""
    K=np.array(keys,float); d=np.diff(K[:,[0,3,4]],axis=0); u=np.r_[0,np.cumsum(np.linalg.norm(d,axis=1))]; t=np.linspace(0,u[-1],nv); C=np.c_[[PchipInterpolator(u,K[:,i])(t) for i in range(8)]].T
    e=8; pad=np.r_[2*C[:1]-C[1:e+1][::-1],C,2*C[-1:]-C[-e-1:-1][::-1]]; S=gaussian_filter1d(pad,smooth,axis=0)[e:-e]; w=np.clip(np.minimum(np.arange(nv),np.arange(nv)[::-1])[:,None]/3.,0,1); C=S*w+C*(1-w)
    a=np.linspace(0,2*np.pi,721)+np.pi/2; c,s=np.cos(a),np.sin(a); P=np.zeros((nu+1,nv,3))
    for j,(z,c0,c1,hw,f,b,nf,nb) in enumerate(C):
        n=np.where(s>1e-12,nb,nf); g=lambda q:np.sign(q)*np.abs(q)**(2/n); up=s>1e-12; x=hw*g(c); y=np.where(up,c1+b*g(s),c0+f*g(s)); q=np.c_[x,y]; l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]; v=np.linspace(0,l[-1],nu+1); P[:,j]=np.c_[np.interp(v,l,q[:,0]),np.interp(v,l,q[:,1]),np.full(nu+1,z)]
    P[-1]=P[0]; return P
TK=[(1091,-46,118,143.6,16,28,2.6,5.),(1104,-46,120,144.6,21,34,2.6,5.),(1150,-46,120,145.2,28,35.5,2.6,5.),(1200,-46,120,146.4,52,35.5,2.6,5.),(1250,-44,120,149,80,35,2.6,5.),(1290,-40,118,151,87,35,2.6,4.6),(1340,-34,112,152,94.5,37,2.6,4.),(1392,-32,104,152,90,34,2.6,3.6),(1428,-28,96,151.2,64,27,2.6,3.4),(1454,-22,86,149.6,31,19,2.8,3.2),(1469,-14,78,147,16,12,3.,3.2),(1476,-6,70,140,8,6,3.,3.),(1478.6,-2,66,128,4,3,3.,3.)]
if __name__=='__main__':
    P=grid2(TK); o=W(obj=solid(P)); o=o.cut(bx(-300,300,-300,300,1478.4,1500)); i=W(obj=solid(offset(P,2.6,ext=0))); zt=1475.8; i=i.intersect(bx(-300,300,-300,300,1000,zt)).union(bx(-139,139,-44,116,1080,1096)); sh=o.cut(i)
    # ---- openings that every panel shares ----
    for s in(1,-1):
        sh=sh.cut(cyl(45.5,(s*130,35,1415),(s,0,0),40)).cut(bx(*sorted((s*136,s*170)),62,93,1444,1472.5).edges('|X').fillet(9))
    sh=sh.cut(cyl(78.8,(0,18,1440),(0,0,1),60))
    LO=[(-105,1330),(-103,1347),(-92,1354.5),(-60,1356),(60,1356),(92,1354.5),(103,1347),(105,1330),(98,1313),(84,1299),(64,1291),(40,1289),(-40,1289),(-64,1291),(-84,1299),(-98,1313)]
    ex=lambda p,y0=-200,y1=-47: W('XZ',origin=(0,y1,0)).polyline(p).close().extrude(y1-y0)
    grow=lambda p,k:[(x+np.sign(x)*k*(abs(x)>50),z+(k if z>1340 else -k if z<1315 else 0)) for x,z in p]
    lid=ex(LO); sh=sh.cut(lid.edges('|Y').fillet(4))
    T=cq.Location(V(0,-98,1262),V(1,0,0),40); sh=sh.cut(W(obj=val(bx(-66,66,-60,0,-17,17).edges('|Y').fillet(14)).moved(T)))
    # ---- colour / panel borders ----
    H1=[(0,1206),(56,1206),(80,1201),(108,1207),(132,1224),(152,1240)]; H1=[(-a,b) for a,b in H1[:0:-1]]+H1
    H2=[(-47,1236.5),(-10,1255),(40,1276),(90,1293),(124,1302),(170,1302)]
    cs=PchipInterpolator(*np.array(H1).T); X=np.linspace(-152,152,61); h1=[(float(x),float(cs(x))) for x in X]; c2=PchipInterpolator(*np.array(H2).T); Y=np.linspace(-47,170,50); h2=[(float(y),float(c2(y))) for y in Y]
    low=lambda k:W('XZ',origin=(0,-47,0)).polyline([(-200,1000),(-200,h1[0][1]+k)]+[(x,z+k) for x,z in h1]+[(200,h1[-1][1]+k),(200,1000)]).close().extrude(150).union(W('YZ',origin=(-200,0,0)).polyline([(-47.2,1000),(-47.2,h2[0][1]+k)]+[(y,z+k) for y,z in h2]+[(h2[-1][0],1000)]).close().extrude(400))
    FUN=[(-116,1331),(-114,1354),(-100,1364.5),(-62,1367),(62,1367),(100,1364.5),(114,1354),(116,1331),(108,1309),(92,1289),(78,1268),(72,1240),(70,1190),(-70,1190),(-72,1240),(-78,1268),(-92,1289),(-108,1309)]
    fun=ex(FUN).edges('|Y').fillet(5); fun2=ex([(x*1.0+np.sign(x)*1.2,z+(1.2 if z>1340 else -1.2 if z<1315 else 0)) for x,z in FUN]).edges('|Y').fillet(5)
    core=sh.intersect(low(-.6)); up=sh.cut(low(.6)); gl=big(up.intersect(fun)); pearl=up.cut(fun2)
    bat=bx(-116,116,122,200,1105,1299.5).edges('|Y').fillet(12); bat2=bx(-117.2,117.2,122,200,1080,1300.7)
    door=big(sh.intersect(bat)); core=core.cut(bat2); pearl=pearl.cut(bat2)
    # battery door: grip pocket and two vertical ribs of slots
    door=door.cut(slot((0,160,1262),104,26,60,r=12)); grip=val(slot((0,146.6,1262),108,30,24,r=13).cut(slot((0,146.6,1262),103,25,40,r=11.5)).intersect(bx(-80,80,147.4,153,1240,1285)))
    # side inlets: tall vertical slots
    for s in(1,-1):
        for k in range(12): 
            y=17+k*8.; 
            if 57<y<70: continue
            core=core.cut(slot((s*145,y+1.6,1155),5.4,74,30,'YZ',r=2.6))
        pearl=pearl.cut(bx(*sorted((s*120,s*170)),36.4,37.6,1400,1500)).cut(bx(*sorted((s*120,s*170)),36.4,37.6,1200,1400))
    pearl=pearl.cut(bx(-200,200,36.4,37.6,1250,1500)).cut(bx(-87,87,100,200,1310.4,1383.6).edges('|Y').fillet(7)).cut(cyl(20.5,(-105,110,1348),(0,1,0),80)).cut(cyl(12.4,(104,110,1356),(0,1,0),80)).cut(cyl(16.4,(104,110,1326),(0,1,0),80))
    ps=pieces(pearl); fr=[q for q in ps if q.Center().y<20 and q.Volume()>2000]; bk=[q for q in ps if q.Center().y>50 and q.Volume()>2000]; print('front pieces',[round(q.Volume()/1000) for q in fr],'back',[round(q.Volume()/1000) for q in bk],'core',[round(q.Volume()/1000) for q in pieces(core)],'gloss',round(val(gl).Volume()/1000))
    add('v2_chest_front',fr,'torso','cover',PEARL,**PM); add('v2_chest_back',bk,'torso','cover',PEARL,**PM)
    add('v2_waist_core',[q for q in pieces(core) if q.Volume()>500],'torso','cover',GRAPH,**GM); add('v2_sensor_panel',gl,'torso','cover',GLOSS,rho=1.2,rough=.12)
    add('v2_battery_door',[val(door),grip],'torso','cover',GRAPH,**GM)
    # ---- LiDAR bay, camera bezel ----
    LI=[(x,z) for x,z in LO]; wall=ex(grow(LO,2.2),-140,-49).cut(ex(LO,-141,-51.2)); inn=W(obj=solid(offset(P,2.75,ext=0)))
    wall=wall.intersect(inn).cut(bx(-33,33,-117,-51,1355,1360)).cut(cyl(31,(0,-84,1350),(0,0,1),20)).cut(bx(-31,31,-71,-19,1270,1304.5)); wall=wall.cut(bx(-150,150,-160,-52,1200,1300).intersect(W(obj=val(bx(-68,68,-60,20,-18.5,18.5)).moved(T))))
    add('v2_lidar_bay',big(wall),'torso','cover',SOFT,rho=1.2,rough=.75)
    bz=big(W(obj=val(bx(-65.8,65.8,-40,-6,-16.8,16.8).edges('|Y').fillet(13.8).cut(bx(-62.6,62.6,-50,2,-14.1,14.1).edges('|Y').fillet(12.1))).moved(T)).intersect(W(obj=solid(offset(P,-.8,ext=0))))); add('v2_camera_bezel',bz,'torso','cover',SOFT,rho=1.2,rough=.4)
    # ---- exhaust grille above the battery: 8 blades, tipped down so rain runs off ----
    g=bx(-86,86,101,150,1311.4,1382.6).edges('|Y').fillet(6).cut(bx(-83,83,90,160,1314.2,1379.8).edges('|Y').fillet(4)); 
    for k in range(8): g=g.union(W('YZ',origin=(-84,0,0)).polyline([(128,1320+k*8.2),(147,1314.6+k*8.2),(147,1316+k*8.2),(128,1321.4+k*8.2)]).close().extrude(168).intersect(bx(-84,84,90,160,1312.4,1381.6)))
    g=g.intersect(W(obj=solid(offset(P,-1.2,ext=0)))); add('v2_exhaust_grille',g,'torso','thermal',GRAPH,rho=1.15,rough=.5)
    # ---- seals between shell and chest frame: keep outside air away from the front bay and the upper chest ----
    inn_=W(obj=solid(offset(P,2.8,ext=0))); sl=[]
    sl+=pieces(inn_.intersect(bx(-160,160,3,160,1304,1306)).cut(bx(-140.2,140.2,-60,118.2,1290,1320)).cut(cyl(17.5,(104,110,1326),(0,1,0),80)))
    sl+=pieces(inn_.intersect(bx(-160,160,-130,5.4,1099,1101)).cut(bx(-140.2,140.2,-48.2,130,1090,1120)))
    for s_ in(1,-1): sl+=pieces(inn_.intersect(bx(*sorted((s_*140.2,s_*160)),3,5.4,1099,1306)))
    sl=[q for q in sl if q.Volume()>60]; print('seals',len(sl),[round(q.Volume()/1000,1) for q in sl]); add('v2_air_seals',sl,'torso','thermal',(.06,.06,.065),rho=.5,rough=.9)
    # ---- neck dish, trim ring, knitted neck sleeve ----
    dish=rev([(62,1446),(65,1454),(70,1465),(74.6,1474),(76.8,1480.2),(82.2,1481.0),(82.2,1479.0),(78.4,1478.8),(76.6,1473),(72.2,1464),(67.2,1453),(64.2,1445.4)],(0,18,0),(0,0,1)); add('v2_neck_dish',dish,'torso','cover',GRAPH,**GM)
    add('v2_neck_trim',rev([(77.0,1481.1),(79.4,1481.1),(79.4,1482.9),(78.2,1483.3),(77.0,1482.6)],(0,18,0),(0,0,1)),'torso','cover',COPPER,**dict(CM,rho=1.2))
    prof=[(75.6,1481),(70,1484.4),(62.5,1486.8),(57,1491),(55.2,1496),(56.2,1499.5),(54.2,1503),(55.2,1506.5),(53.2,1510),(53.6,1514)]; t=1.5; q=np.array(prof); T_=np.gradient(q,axis=0); n=np.c_[-T_[:,1],T_[:,0]]; n/=np.linalg.norm(n,axis=1)[:,None]; q2=q+n*t; 
    if q2[-1,0]>q[-1,0]: q2=q-n*t
    add('v2_neck_sleeve',rev([tuple(x) for x in q]+[tuple(x) for x in q2[::-1]],(0,18,0),(0,0,1)),'head','cover',SOFT,rho=.6,rough=.95)
    # ---- pelvis ----
    PK=[(967,30,30,163.4,72,76,3.1,3.1),(978,30,30,165,73,77,3.1,3.1),(1004,30,30,165.4,73.5,78,3.,3.),(1032,30,30,160,72,77,2.8,2.8),(1056,30,30,140,71,76,2.6,2.7),(1070,30,30,120,73,76,2.4,2.6),(1080.6,30,30,106,73,75,2.3,2.5)]
    Pp=grid2(PK,nu=100,nv=30); po=W(obj=solid(Pp)); pi=W(obj=solid(offset(Pp,2.4,ext=6.))); pv=po.cut(pi); PL=[(-170,1040),(-120,1034),(-60,1022),(0,1016),(60,1022),(120,1034),(170,1040)]
    c3=PchipInterpolator(*np.array(PL).T); zz=lambda k:[(float(x),float(c3(x))+k) for x in np.linspace(-170,170,41)]; reg=lambda k:W('XZ',origin=(0,200,0)).polyline([(-170,900)]+zz(k)+[(170,900)]).close().extrude(400)
    bot=pv.intersect(reg(-.6)); top=pv.cut(reg(.6))
    for k in range(9): top=top.cut(slot((-36+9*k,100,1062),4,20,60))
    add('v2_pelvis',big(bot),'pelvis','cover',PEARL,**PM); add('v2_waist_belt',big(top),'pelvis','cover',GRAPH,**GM)
    # ---- hip roll motor: rear drum + disc (hip yaw link) ----
    HZ=870.; A=lambda n,s,l,c,m,**k: add(n,s,l,'cover',c,mirror=True,**dict(m,**k)); Yd=(0,1,0)
    dr=rev(arcprof(72.2,72.2,102,178,1.2)+[(70.2,h) for h in(178,102)],(100,0,HZ),Yd).cut(bx(20,47,90,200,780,980)).intersect(sector((100,142,HZ),Yd,(1,0,0),-58,238,140,120))    # open at the top for the cables
    A('v2_hip_rear_drum',dr,'hip_yaw',GRAPH,GM)
    c=disc_cap((100,176.3,HZ),Yd,49.,5.).cut(rev([(32.4,4.6),(36.6,4.6),(36.6,16),(32.4,16)],(100,176.3,HZ),Yd)); c=c.cut(bx(58,142,170,200,928,960)) if False else c
    A('v2_disc_hip_rear',c,'hip_yaw',PEARL,PM); A('v2_ring_hip_rear',rev([(32.6,4.7),(36.4,4.7),(36.4,7.0),(35.8,7.5),(33.2,7.5),(32.6,7.0)],(100,176.3,HZ),Yd),'hip_yaw',COPPER,CM,rho=1.2)
    save()
