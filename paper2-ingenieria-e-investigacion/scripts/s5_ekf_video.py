import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rutas import *
import sys, os, json, glob, math
import numpy as np
from scipy.optimize import least_squares
import modelo5b as m, video_real as vr
L=os.path.join(DATOS,"S5","lecturas")
def fkv(q1,q2):
    return np.array([m.fk(a,b)[2] for a,b in zip(q1,q2)])*1000.0
def hms(s): h,mi,se=int(s[:2]),int(s[2:4]),int(s[4:6]); return h*3600+mi*60+se
def run(d):
    a=np.genfromtxt(d+"/imu.csv",delimiter=",",names=True); i=json.load(open(d+"/info.json",encoding="utf-8")); return a,i
VID={"20261201_101500":["10-15-10","10-15-20","10-15-34","10-15-45","10-17-19"],"20261201_102029":["10-20-42","10-22-20"]}
res=[]; todas=[]
for vid,tags in VID.items():
    v=np.genfromtxt(os.path.join(DATOS,"marcador","S5_%s_marcador.csv"%vid),delimiter=",",names=True)
    G,Pv,rmsq=vr.rectificar(v); tv=v["t_s"]; Pv=Pv*[1,-1]   # espejo (calibracion: True)
    ok=np.all(np.isfinite(Pv),axis=1); print("\nVIDEO",vid,"marcador %.1f%%  cuadro 20 mm RMS %.2f mm"%(100*ok.mean(),rmsq))
    Pi=np.column_stack([np.interp(tv,tv[ok],Pv[ok,k]) for k in range(2)])
    rej=np.arange(tv[0],tv[-1],0.005)
    Pr=np.column_stack([np.interp(rej,tv,Pi[:,k]) for k in range(2)])
    sv=np.convolve(np.hypot(*np.gradient(Pr,rej,axis=0).T),np.ones(9)/9,"same")
    t_vid0=hms(vid[9:])
    runs=[]
    for tg in tags:
        d=glob.glob(L+"/2026-12-01_%s_*"%tg)[0]; a,i=run(d)
        t=a["t_s"]; m_=t>=0
        hh,mm_,ss=[float(x) for x in i["fecha"].split()[1].split(":")]
        c0=hh*3600+mm_*60+ss-i["duracion_s"]-t_vid0
        Pc=fkv(np.radians(a["q1_deg"]),np.radians(a["q2_deg"]))
        sc=np.hypot(*np.gradient(Pc,t,axis=0).T)
        best=None
        for dd in np.arange(c0-6,c0+6,0.01):
            mv=np.interp(t[m_]+dd,rej,sv,left=np.nan,right=np.nan); k=np.isfinite(mv)
            if k.mean()<0.95: continue
            r=np.corrcoef(mv[k],sc[m_][k])[0,1]
            if best is None or r>best[0]: best=(r,dd)
        runs.append(dict(d=d,a=a,i=i,t=t,Pc=Pc,r_vel=best[0],d0=best[1],c0=c0))
    todas.extend(runs)
    # pose de la camara con los reposos de la transferencia (mismo metodo que la calibracion, modelo nominal)
    pts=[]
    for R in runs:
        a,t=R["a"],R["t"]
        q1,q2=a["q1_deg"],a["q2_deg"]; mov=np.r_[True,(np.abs(np.diff(q1))+np.abs(np.diff(q2)))>1e-9]
        i0=None
        for k in range(len(t)):
            if not mov[k] and i0 is None: i0=k
            if (mov[k] or k==len(t)-1) and i0 is not None:
                if t[k-1]-t[i0]>=1.2 and t[i0]>0:
                    w=(tv>=t[k-1]+R["d0"]-0.8)&(tv<=t[k-1]+R["d0"])&ok
                    if w.sum()>20: pts.append((R["Pc"][i0,0],R["Pc"][i0,1],np.median(Pv[w,0]),np.median(Pv[w,1])))
                i0=None
    P=np.array(pts)
    def rs(x): c,s=math.cos(x[0]),math.sin(x[0]); return np.r_[c*P[:,2]-s*P[:,3]+x[1]-P[:,0], s*P[:,2]+c*P[:,3]+x[2]-P[:,1]]
    best=min((least_squares(rs,[th,0,0]) for th in np.radians(np.arange(0,360,30))),key=lambda s:s.cost)
    e=np.hypot(*best.fun.reshape(2,-1)); print("pose con %d reposos: RMS %.2f mm max %.2f"%(len(P),np.sqrt(np.mean(e**2)),e.max()))
    th,tx,ty=best.x; c,s=math.cos(th),math.sin(th)
    Prob=np.column_stack([c*Pv[:,0]-s*Pv[:,1]+tx, s*Pv[:,0]+c*Pv[:,1]+ty])
    # phi3 del video y sincronizacion fina con el giroscopio
    qv=np.array([vr.ik(x/1000,y/1000) for x,y in Prob])
    f3=vr.phi3(qv[:,0],qv[:,1]); f3r=np.interp(rej,tv,f3); w3=np.convolve(np.gradient(f3r,rej),np.ones(9)/9,"same")*57.29578*1.031
    for R in runs:
        a,t=R["a"],R["t"]; m_=t>=0; gz=a["gz"]-np.median(a["gz"][t<0]) if (t<0).sum()>10 else a["gz"]
        best=None
        for dd in np.arange(R["d0"]-0.3,R["d0"]+0.3,0.002):
            mv=np.interp(t[m_]+dd,rej,w3,left=np.nan,right=np.nan); k=np.isfinite(mv)
            r=np.corrcoef(mv[k],gz[m_][k])[0,1]
            if best is None or r>best[0]: best=(r,dd)
        R["r_gz"],R["d"]=best
        tt=t[m_]+R["d"]
        Pvid=np.column_stack([np.interp(tt,tv,Prob[:,k]) for k in range(2)])
        Pe=fkv(np.radians(a["q1_ekf_deg"][m_]),np.radians(a["q2_ekf_deg"][m_]))
        Pp=R["Pc"][m_]
        ee=np.hypot(*(Pe-Pvid).T); ep=np.hypot(*(Pp-Pvid).T)
        R.update(e_ekf=ee,e_pul=ep,tt=t[m_])
        print("%s %-24s c=%3.0f | sinc: r_vel %.2f (d %.2f s, reloj %.2f) r_gz %.3f | error vs video: EKF RMS %.2f p95 %.2f max %.2f mm | solo pulsos RMS %.2f p95 %.2f max %.2f mm"%(
            os.path.basename(R["d"] if isinstance(R["d"],str) else R["i"]["nombre"])[:0]+R["i"]["fecha"][11:],R["i"]["nombre"][:24],R["i"]["carga_g"],R["r_vel"],R["d"],R["c0"],R["r_gz"],
            np.sqrt(np.mean(ee**2)),np.percentile(ee,95),ee.max(),np.sqrt(np.mean(ep**2)),np.percentile(ep,95),ep.max()))
        res.append(dict(video=vid,run=R["i"]["fecha"],nombre=R["i"]["nombre"],carga=R["i"]["carga_g"],r_vel=R["r_vel"],r_gz=R["r_gz"],
                        ekf_rms=float(np.sqrt(np.mean(ee**2))),ekf_p95=float(np.percentile(ee,95)),pul_rms=float(np.sqrt(np.mean(ep**2))),pul_p95=float(np.percentile(ep,95))))
json.dump(res,open(os.path.join(RES,"s5_ekf_video.json"),"w"),indent=1,ensure_ascii=False)

import pickle
pickle.dump([dict(nombre=R["i"]["nombre"],carga=R["i"]["carga_g"],fecha=R["i"]["fecha"],tt=R["tt"],e_ekf=R["e_ekf"],e_pul=R["e_pul"]) for R in todas],open(os.path.join(CACHE,"s5_series.pkl"),"wb"))
