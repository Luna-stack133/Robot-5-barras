"""Etapa 2: metricas preregistradas por corrida (video + IMU)."""
import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rutas import *
import sys, os, json, glob, pickle, math
import numpy as np
from scipy.signal import butter, filtfilt
import modelo5b as m

def fk(q1d,q2d): return np.array([m.fk(a,b)[2] for a,b in zip(np.radians(q1d),np.radians(q2d))])*1000.0
def dist_polyline(P,L):
    """distancia minima de cada punto P a la polilinea L"""
    A=L[:-1]; Bv=L[1:]; AB=Bv-A; n2=np.maximum((AB**2).sum(1),1e-12)
    out=np.empty(len(P))
    for i,p in enumerate(P):
        t=np.clip(((p-A)*AB).sum(1)/n2,0,1); C=A+t[:,None]*AB; out[i]=np.sqrt(((C-p)**2).sum(1)).min()
    return out
def asentamiento(t,e,t0,t1,banda,sost=0.2):
    """primer instante >= t0 en que e entra a la banda y se mantiene sost s; censurado si no antes de t1"""
    sel=(t>=t0)&(t<=t1); tt=t[sel]; ee=e[sel]
    if len(tt)<3: return np.nan,True
    dentro=ee<=banda
    for k in range(len(tt)):
        if dentro[k]:
            j=np.searchsorted(tt,tt[k]+sost)
            if j>=len(tt): break
            if dentro[k:j+1].all(): return tt[k]-t0,False
    return t1-t0,True
bb,aa=butter(2,[2/50,4/50],btype="band")
filas=[]
for f in sorted(glob.glob(os.path.join(CACHE,"corridas","*.pkl"))):
    r=pickle.load(open(f,"rb")); dis=r["dis"]
    if not dis: continue
    d=r["name"]; ses=r["ses"]
    a=np.genfromtxt(glob.glob(os.path.join(DATOS,ses,"lecturas",d,"imu.csv"))[0],delimiter=",",names=True)
    t=a["t_s"]; Pp=fk(a["q1_plan_deg"],a["q2_plan_deg"])
    tv,xv,yv=r["tv"],r["xv"],r["yv"]; Pv=np.column_stack([xv,yv])
    sp=np.r_[0,np.hypot(*np.diff(Pp,axis=0).T)]; mov=sp>1e-4
    # segmentos de movimiento del plan
    segs=[]; i0=None
    for k in range(len(t)):
        if mov[k] and i0 is None: i0=k-1 if k>0 else 0
        if (not mov[k]) and i0 is not None: segs.append((i0,k)); i0=None
    if i0 is not None: segs.append((i0,len(t)-1))
    # unir trozos separados por pausas cortas (< 0.3 s): una pausa real dura 2 s
    mg=[]
    for i,j in segs:
        if mg and t[i]-t[mg[-1][1]]<0.3: mg[-1]=(mg[-1][0],j)
        else: mg.append((i,j))
    segs=[(i,j) for i,j in mg if sp[i+1:j+1].sum()>5]
    info=r["info"]; c=info["correccion_imu"]
    tarea="Transferencia" if "Pick" in d else ("Circulo" if "rculo" in d else "Cuadrado")
    est=dis.get("estrategia"); row=dict(ses=ses,corrida=int(dis["corrida"]),bloque=int(dis["bloque"]),tarea=tarea,est=est,
        carga=("con" if info["carga_g"]>0 else "sin"),FF=int(est in "BD"),IMU=int(est in "CD"),carpeta=d,video=r["video"],r_gz=r["r_gz"],pose_rms=r["pose_rms"],
        circulo=dis.get("circulo",""))
    # vibracion 2-4 Hz (IMU), en recorrido y 1 s despues de cada parada
    tu=np.arange(t[0],t[-1],0.01); gz=np.interp(tu,t,a["gz"]); gf=filtfilt(bb,aa,gz)
    vent=np.zeros(len(tu),bool)
    for i,j in segs: vent|=(tu>=t[i])&(tu<=t[j]+1.0)
    row["vib24"]=float(np.sqrt(np.mean(gf[vent]**2)))
    dq=np.maximum(np.abs(a["dq1_aplicada_deg"]),np.abs(a["dq2_aplicada_deg"])); row["sat_dq"]=float(np.mean(dq>=0.99)) if row["IMU"] else 0.0
    row["sat_ff"]=float(np.mean(np.maximum(np.abs(a["ff1_deg"]),np.abs(a["ff2_deg"]))>=9.99))
    row["eventos"]=len(c.get("eventos") or [])
    if tarea in ("Cuadrado","Circulo"):
        i,j=segs[0][0],segs[-1][1]; ts,te=t[i],t[j]
        Lp=Pp[i:j+1]; sel=(tv>=ts)&(tv<=te)
        e=dist_polyline(Pv[sel],Lp)
        row.update(cont_rms=float(np.sqrt(np.mean(e**2))),cont_p95=float(np.percentile(e,95)),cont_max=float(e.max()))
        # parada final
        tfin=tv[-1]; rest=(tv>=tfin-0.5)&(tv<=tfin); Pf=Pv[rest].mean(0)
        post=tv>=te; ef=np.hypot(*(Pv-Pf).T)
        row["sobrepaso"]=float(ef[post].max()); row["ts1"],row["ts1_c"]=asentamiento(tv,ef,te,tfin,1.0); row["ts05"],row["ts05_c"]=asentamiento(tv,ef,te,tfin,0.5)
        row["est_error"]=float(np.hypot(*(Pf-Pp[-1])))
        if tarea=="Circulo":   # sin el tramo de aproximacion: desde que el plan pasa por arriba (75,240)
            k0=np.argmin(np.hypot(Lp[:,0]-75,Lp[:,1]-240)+1e3*(np.arange(len(Lp))<0)) 
            # primera vez cerca de (75,240) y luego toda la vuelta
            cerca=np.where(np.hypot(Lp[:,0]-75,Lp[:,1]-240)<1.0)[0]
            if len(cerca): 
                ts2=t[i+cerca[0]]; sel2=(tv>=ts2)&(tv<=te); e2=dist_polyline(Pv[sel2],Lp[cerca[0]:])
                row.update(cont_rms=float(np.sqrt(np.mean(e2**2))),cont_p95=float(np.percentile(e2,95)),cont_max=float(e2.max()))
    else:
        arr=[]
        for n,(i,j) in enumerate(segs):
            te=t[j]; tnext=t[segs[n+1][0]] if n+1<len(segs) else tv[-1]
            rest=(tv>=tnext-0.5)&(tv<=tnext); 
            if rest.sum()<10: continue
            Pf=Pv[rest].mean(0); ef=np.hypot(*(Pv-Pf).T); post=(tv>=te)&(tv<=tnext)
            if post.sum()<10 or tnext-te<0.6: continue
            s1,c1=asentamiento(tv,ef,te,tnext,1.0); s05,c05=asentamiento(tv,ef,te,tnext,0.5)
            punto="tomar" if Pp[j,0]<75 else "dejar"
            arr.append(dict(n=n,punto=punto,sob=ef[post].max(),ts1=s1,c1=c1,ts05=s05,c05=c05,est=np.hypot(*(Pf-Pp[j])),Pf=Pf,tmove=t[j]-t[i]))
        row["n_arribos"]=len(arr)
        for clave,k in (("sobrepaso","sob"),("ts1","ts1"),("ts05","ts05"),("est_error","est")):
            row[clave]=float(np.mean([np.median([x[k] for x in arr if x["punto"]==p]) for p in ("tomar","dejar")]))
        row["ts1_c"]=float(np.mean([x["c1"] for x in arr])); row["ts05_c"]=float(np.mean([x["c05"] for x in arr]))
        rp=[];der=[]
        for p in ("tomar","dejar"):
            X=np.array([x["Pf"] for x in arr if x["punto"]==p])
            if len(X)>2:
                Y=X[1:]; l=np.hypot(*(Y-Y.mean(0)).T); rp.append(l.mean()+3*l.std(ddof=1))
                k=np.arange(len(X)); der.append(np.hypot(np.polyfit(k,X[:,0],1)[0],np.polyfit(k,X[:,1],1)[0]))
        row["RP"]=float(np.mean(rp)); row["deriva"]=float(np.mean(der))
        row["t_ciclo_05"]=float(2*np.mean([x["tmove"]+x["ts05"] for x in arr]))
    filas.append(row)
json.dump(filas,open(os.path.join(RES,"metricas.json"),"w"),indent=0,default=float)
import pandas as pd
df=pd.DataFrame(filas); df.to_csv(os.path.join(RES,"metricas_corrida.csv"),index=False)
pd.set_option("display.width",250)
print(df.groupby(["tarea","carga","est"])[["cont_rms","cont_p95","cont_max","sobrepaso","ts1","ts05","ts1_c","ts05_c","est_error","RP","deriva","vib24","sat_dq"]].mean().round(3).to_string())
print(df[df.tarea=="Circulo"].groupby(["circulo","est"])[["cont_rms","cont_p95","sobrepaso","ts1","vib24"]].mean().round(3))
