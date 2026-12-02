"""Etapa 3: modelo factorial por tarea (FF x IMU x carga + sesion), contrastes emparejados por bloque y Holm."""
import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rutas import *
import numpy as np, pandas as pd, itertools, json
from scipy import stats
df=pd.read_csv(os.path.join(RES,"metricas_corrida.csv"))
FR=1/60.0
for c in ("ts1","ts05"): df[c]=df[c].clip(lower=FR)
LOG={"ts1","ts05"}
MET={"Cuadrado":["cont_rms","cont_p95","cont_max","sobrepaso","ts1","ts05","est_error","vib24"],
     "Transferencia":["sobrepaso","ts1","ts05","est_error","RP","deriva","vib24","t_ciclo_05"]}
PRINC={"Cuadrado":["cont_rms","sobrepaso","ts1","est_error"],"Transferencia":["sobrepaso","ts1","est_error","RP"]}
def ols(d,y):
    X=pd.DataFrame({"c":1.0,"S7":(d.ses=="S7").astype(float)})
    f=(d.FF*2-1).astype(float); i=(d.IMU*2-1).astype(float); l=(d.carga=="con").astype(float)*2-1
    X["FF"]=f; X["IMU"]=i; X["carga"]=l; X["FFxIMU"]=f*i; X["FFxcarga"]=f*l; X["IMUxcarga"]=i*l; X["FFxIMUxcarga"]=f*i*l
    A=X.values; b,res,rk,sv=np.linalg.lstsq(A,y,rcond=None); e=y-A@b; dof=len(y)-A.shape[1]; s2=e@e/dof
    se=np.sqrt(np.diag(s2*np.linalg.inv(A.T@A))); tt=b/se; p=2*stats.t.sf(abs(tt),dof); q=stats.t.ppf(0.975,dof)
    # efecto = diferencia entre niveles = 2*coef (codificacion +-1)
    return {k:dict(efecto=2*b[n],ic=(2*(b[n]-q*se[n]),2*(b[n]+q*se[n])),p=p[n]) for n,k in enumerate(X.columns)}, dof, np.sqrt(s2), stats.shapiro(e).pvalue
salida={}
for tarea,mets in MET.items():
    d=df[df.tarea==tarea].copy()
    print("\n================",tarea,"n=",len(d))
    for y in mets:
        v=d[y].values.astype(float); yy=np.log(v) if y in LOG else v
        R,dof,sres,psw=ols(d,yy)
        u=(lambda x:"x%.2f"%np.exp(x)) if y in LOG else (lambda x:"%+.3f"%x)
        print("%-11s FF %s [%s, %s] p=%.2g | IMU %s [%s, %s] p=%.2g | IMUxcarga %s p=%.2g | FFxIMU %s p=%.2g | carga %s p=%.2g | sesion p=%.2g | Shapiro p=%.2f"%(
            y,u(R["FF"]["efecto"]),u(R["FF"]["ic"][0]),u(R["FF"]["ic"][1]),R["FF"]["p"],u(R["IMU"]["efecto"]),u(R["IMU"]["ic"][0]),u(R["IMU"]["ic"][1]),R["IMU"]["p"],
            u(R["IMUxcarga"]["efecto"]),R["IMUxcarga"]["p"],u(R["FFxIMU"]["efecto"]),R["FFxIMU"]["p"],u(R["carga"]["efecto"]),R["carga"]["p"],R["S7"]["p"],psw))
        salida[(tarea,y)]=R
    print("-- contrastes emparejados por bloque (8 bloques): media de la diferencia [IC95] p")
    for y in mets:
        p=d.pivot_table(index="bloque",columns="est",values=y); 
        if y in LOG: p=np.log(p)
        txt=[]
        for a_,b_ in (("C","A"),("B","A"),("D","B"),("D","C")):
            x=(p[a_]-p[b_]).dropna(); m_=x.mean(); h=stats.t.ppf(0.975,len(x)-1)*x.std(ddof=1)/np.sqrt(len(x)); pv=stats.ttest_1samp(x,0).pvalue
            if y in LOG: txt.append("%s/%s x%.2f [%.2f,%.2f] p=%.2g"%(a_,b_,np.exp(m_),np.exp(m_-h),np.exp(m_+h),pv))
            else: txt.append("%s-%s %+.3f [%+.3f,%+.3f] p=%.2g"%(a_,b_,m_,m_-h,m_+h,pv))
        print("%-11s "%y+" | ".join(txt))
    # Holm para el efecto IMU en las metricas principales
    ps=[(y,salida[(tarea,y)]["IMU"]["p"]) for y in PRINC[tarea]]; ps.sort(key=lambda z:z[1]); k=len(ps)
    print("-- Holm (efecto principal IMU):", ", ".join("%s p=%.2g -> %s"%(y,pv, "sig" if pv<0.05/(k-i) else "ns") for i,(y,pv) in enumerate(ps)))
    ps=[(y,salida[(tarea,y)]["FF"]["p"]) for y in PRINC[tarea]]; ps.sort(key=lambda z:z[1])
    print("-- Holm (efecto principal FF):", ", ".join("%s p=%.2g -> %s"%(y,pv, "sig" if pv<0.05/(k-i) else "ns") for i,(y,pv) in enumerate(ps)))
# sensibilidad: cuadrados solo S7 (calibracion de 18 puntos)
d=df[(df.tarea=="Cuadrado")&(df.ses=="S7")]
p=d.pivot_table(index="bloque",columns="est",values="cont_rms")
print("\nSensibilidad cuadrado solo S7 (cont_rms): medias",p.mean().round(3).to_dict(),"D-B",round((p.D-p.B).mean(),3),"p=%.2g"%stats.ttest_1samp(p.D-p.B,0).pvalue,"C-A",round((p.C-p.A).mean(),3),"p=%.2g"%stats.ttest_1samp(p.C-p.A,0).pvalue)
# circulos
d=df[df.tarea=="Circulo"]
print("\nCirculos (S8):")
for v in ("200/2000","100/1000"):
    dd=d[d.circulo==v]; p=dd.pivot_table(index="bloque",columns="est",values="cont_rms"); p2=dd.pivot_table(index="bloque",columns="est",values="ts1")
    x=p.C-p.A
    print(v,"cont_rms A %.2f C %.2f  C-A %+.2f [%+.2f,%+.2f] p=%.2g (4 bloques; el bloque con la aproximacion ya recortada)"%(p.A.mean(),p.C.mean(),x.mean(),x.mean()-stats.t.ppf(.975,3)*x.std(ddof=1)/2,x.mean()+stats.t.ppf(.975,3)*x.std(ddof=1)/2,stats.ttest_1samp(x,0).pvalue),
          "| ts1 A %.2f C %.2f s"%(p2.A.mean(),p2.C.mean()))
