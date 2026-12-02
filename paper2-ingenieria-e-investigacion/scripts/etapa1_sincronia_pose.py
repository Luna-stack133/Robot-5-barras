"""Etapa 1: rectificar cada video, sincronizar cada corrida y fijar la pose de la camara. Guarda corridas/*.npz"""
import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rutas import *
os.makedirs(os.path.join(CACHE,'corridas'),exist_ok=True)
import sys, os, json, glob, math, csv, pickle
import numpy as np
from scipy.optimize import least_squares
import modelo5b as m, video_real as vr

KG=1.031*57.29578
def fk(q1d,q2d): return np.array([m.fk(a,b)[2] for a,b in zip(np.radians(q1d),np.radians(q2d))])*1000.0
def hms(s): return int(s[:2])*3600+int(s[2:4])*60+int(s[4:6])
def sm(x,n): return np.convolve(x,np.ones(n)/n,"same")
VID={"S6":[("20261201_140214",1),("20261201_140933",2),("20261201_141829",3),("20261201_142008",4),("20261201_142531",5),("20261201_143303",6),("20261201_144047",7),("20261201_144207",8)],
     "S7":[("20261201_155607",9),("20261201_160552",10),("20261201_160848",11),("20261201_161151",12),("20261201_162232",13),("20261201_162601",14),("20261201_162908",15),("20261201_163813",16)],
     "S8":[("20261201_173006",1),("20261201_173501",2)]}
orden=list(csv.DictReader(open(os.path.join(DATOS,"orden_doe.csv")))); orden8=list(csv.DictReader(open(os.path.join(DATOS,"orden_s8.csv"))))
EXCL={"2026-12-01_16-24-35_Figura_Cuadrado_c101g"}
def runs_of(ses):
    out=[]
    for d in sorted(glob.glob(os.path.join(DATOS,ses,"lecturas","2026-12-01*"))):
        i=json.load(open(d+"/info.json",encoding="utf-8"))
        hh,mi,ss=[float(x) for x in i["fecha"].split()[1].split(":")]
        out.append(dict(d=d,name=os.path.basename(d),info=i,t0=hh*3600+mi*60+ss-i["duracion_s"]))
    return out
def load(d):
    a=np.genfromtxt(d+"/imu.csv",delimiter=",",names=True); return a
resumen=[]
for ses,vids in VID.items():
    runs=runs_of(ses)
    # asignar diseño
    exp=[r for r in runs if ("Ir_a" not in r["name"] and "Secuencia" not in r["name"] and "Golpes" not in r["name"] and r["name"] not in EXCL)]
    if ses=="S8": des=orden8
    else: des=[o for o in orden if o["sesion"]==ses]
    assert len(exp)==len(des),(ses,len(exp),len(des))
    for r,o in zip(exp,des): r["dis"]=o
    for vid,blk in vids:
        v=np.genfromtxt(os.path.join(DATOS,"marcador","%s_%s_marcador.csv"%(ses,vid)),delimiter=",",names=True)
        G,Pv,rq=vr.rectificar(v); Pv=Pv*[1,-1]; tv=v["t_s"]; ok=np.all(np.isfinite(Pv),axis=1)
        dur=tv[-1]; tv0=hms(vid[9:])
        rej=np.arange(tv[0],tv[-1],0.005); Pr=np.column_stack([np.interp(rej,tv[ok],Pv[ok,k]) for k in range(2)])
        sv=sm(np.hypot(*np.gradient(Pr,rej,axis=0).T),9)
        mine=[r for r in runs if tv0-2<=r["t0"]<=tv0+dur-1]
        # sincronia gruesa por rapidez (no depende de la pose)
        for r in mine:
            a=load(r["d"]); r["a"]=a; t=a["t_s"]; mm=t>=0
            Pc=fk(a["q1_deg"],a["q2_deg"]); r["Pc"]=Pc
            sc=np.hypot(*np.gradient(Pc,t,axis=0).T); c0=r["t0"]-tv0
            best=None
            for dd in np.arange(c0-4,c0+4,0.01):
                mv=np.interp(t[mm]+dd,rej,sv,left=np.nan,right=np.nan); kk=np.isfinite(mv)
                if kk.mean()<0.9 or sc[mm][kk].std()<1e-6: continue
                rr=np.corrcoef(mv[kk],sc[mm][kk])[0,1]
                if best is None or rr>best[0]: best=(rr,dd)
            r["rv"],r["d0"]=best if best else (np.nan,c0)
        # reposos: plan quieto >= 1.2 s -> mediana del video en los ultimos 0.8 s
        pts=[]
        hay_cal=any("Secuencia" in r["name"] for r in mine)
        for r in mine:
            if hay_cal and "Secuencia" not in r["name"]: continue
            if not (r.get("dis") or "Secuencia" in r["name"]) or not (r["rv"]>0.5): continue
            a=r["a"]; t=a["t_s"]; q1,q2=a["q1_plan_deg"],a["q2_plan_deg"]; Ppl=fk(q1,q2)
            mov=np.r_[True,(np.abs(np.diff(q1))+np.abs(np.diff(q2)))>1e-9]; i0=None
            for k in range(len(t)):
                if not mov[k] and i0 is None: i0=k
                if (mov[k] or k==len(t)-1) and i0 is not None:
                    if t[k-1]-t[i0]>=1.2:
                        w=(tv>=t[k-1]+r["d0"]-0.8)&(tv<=t[k-1]+r["d0"])&ok
                        if w.sum()>20: pts.append((Ppl[i0,0],Ppl[i0,1],np.median(Pv[w,0]),np.median(Pv[w,1])))
                    i0=None
        P=np.array(pts); locs=np.unique(np.round(P[:,:2]),axis=0) if len(P) else []
        if len(locs)>=2:
            def rs(x):
                k=math.exp(x[3]); c,s=k*math.cos(x[0]),k*math.sin(x[0]); return np.r_[c*P[:,2]-s*P[:,3]+x[1]-P[:,0], s*P[:,2]+c*P[:,3]+x[2]-P[:,1]]
            sol=min((least_squares(rs,[th,0,0,0],loss="soft_l1",f_scale=2.0,bounds=([-np.inf,-np.inf,-np.inf,-0.1],[np.inf,np.inf,np.inf,0.1])) for th in np.radians(np.arange(0,360,30))),key=lambda s_:s_.cost)
            th,tx,ty,lk=sol.x; esc=math.exp(lk); e=np.hypot(*sol.fun.reshape(2,-1)); metodo="reposos (%d en %d puntos), escala %.4f"%(len(P),len(locs),esc)
        else:
            # cuadrados de S6: giro por la direccion de los tramos rectos, traslacion por el reposo en (25,240)
            angs=[]
            for r in mine:
                a=r["a"]; t=a["t_s"]; Pp=fk(a["q1_plan_deg"],a["q2_plan_deg"]); vp=np.gradient(Pp,t,axis=0); spd=np.hypot(*vp.T)
                sel=(spd>0.9*spd.max())&(t>0)
                tt=t[sel]+r["d0"]; vv=np.column_stack([np.interp(tt,rej,sm(np.gradient(Pr[:,k],rej),21)) for k in range(2)])
                da=np.arctan2(vp[sel,1],vp[sel,0])-np.arctan2(vv[:,1],vv[:,0]); angs+=list(np.angle(np.exp(1j*da)))
            th=float(np.angle(np.mean(np.exp(1j*np.array(angs)))))
            c,s=math.cos(th),math.sin(th); R_=np.array([[c,-s],[s,c]])
            tr=P[:,:2]-(R_@P[:,2:].T).T; tx,ty=np.median(tr,axis=0); e=np.hypot(*(tr-[tx,ty]).T)
            esc=1.0; metodo="giro por tramos rectos (%d muestras), traslacion por %d reposos en (25,240)"%(len(angs),len(P))
        c,s=esc*math.cos(th),esc*math.sin(th)
        Prob=np.column_stack([c*Pv[:,0]-s*Pv[:,1]+tx, s*Pv[:,0]+c*Pv[:,1]+ty])
        qv=np.array([vr.ik(x/1000,y/1000) if np.isfinite(x) else (np.nan,np.nan) for x,y in Prob])
        f3=vr.phi3(qv[:,0],qv[:,1]); g3=np.isfinite(f3)
        f3r=np.interp(rej,tv[g3],np.unwrap(f3[g3])); w3=sm(np.gradient(f3r,rej),9)*KG
        print("\n%s %s bloque %s: %d cuadros, marcador %.1f%%, cuadro 20 mm %.2f mm, pose %s: RMS %.2f max %.2f mm, giro %.2f deg"%(ses,vid,blk,len(tv),100*ok.mean(),rq,metodo,np.sqrt(np.mean(e**2)),e.max(),np.degrees(th)))
        for r in mine:
            a=r["a"]; t=a["t_s"]; mm=t>=0
            gz=a["gz"]-(np.median(a["gz"][t<0]) if (t<0).sum()>5 else 0)
            best=None
            for dd in np.arange(r["d0"]-0.3,r["d0"]+0.3,0.002):
                mv=np.interp(t[mm]+dd,rej,w3,left=np.nan,right=np.nan); kk=np.isfinite(mv)
                if kk.mean()<0.9: continue
                rr=np.corrcoef(mv[kk],gz[mm][kk])[0,1]
                if best is None or rr>best[0]: best=(rr,dd)
            r["rg"],r["d"]=best
            dis=r.get("dis",{})
            sel=(tv>=t[0]+r["d"]-0.01)&(tv<=t[-1]+r["d"]+0.01)
            out=dict(ses=ses,video=vid,name=r["name"],info=r["info"],dis=dis,d=r["d"],r_gz=r["rg"],r_vel=r["rv"],pose_rms=float(np.sqrt(np.mean(e**2))),pose_metodo=metodo,escala=esc,
                     tv=tv[sel]-r["d"],xv=Prob[sel,0],yv=Prob[sel,1],okv=ok[sel],lado=v["lado_px"][sel])
            pickle.dump(out,open(os.path.join(CACHE,"corridas",r["name"]+".pkl"),"wb"))
            tipo="DOE" if dis else ("calib" if "Secuencia" in r["name"] else ("excl" if r["name"] in EXCL else "otro"))
            resumen.append((ses,vid,r["name"],tipo,round(r["rv"],3),round(r["rg"],4),round(r["d"],3)))
            print("   %-55s %-5s r_vel %.2f  r_gz %.4f  d %.2f"%(r["name"][11:],tipo,r["rv"],r["rg"],r["d"]))
json.dump(resumen,open(os.path.join(RES,"sincronia.json"),"w"))
