import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rutas import *
import sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from estilo import *
import numpy as np, pandas as pd, matplotlib.pyplot as plt
from scipy import stats
from matplotlib.lines import Line2D
df=pd.read_csv(os.path.join(RES,"metricas_corrida.csv")); df["ts1"]=df.ts1.clip(1/60)
sq=df[df.tarea=="Cuadrado"]; tr=df[df.tarea=="Transferencia"]
def gm_ci(v):
    l=np.log(v); m=l.mean(); h=stats.t.ppf(.975,len(l)-1)*l.std(ddof=1)/np.sqrt(len(l)); return np.exp(m),np.exp(m-h),np.exp(m+h)
def m_ci(v):
    m=v.mean(); h=stats.t.ppf(.975,len(v)-1)*v.std(ddof=1)/np.sqrt(len(v)); return m,m-h,m+h
fig=plt.figure(figsize=(17.5*CM,7.0*CM)); gs=fig.add_gridspec(1,3,wspace=0.45)
# a: Pareto cuadrado
ax=fig.add_subplot(gs[0])
for e in "ABCD":
    for c in ("sin","con"):
        d=sq[(sq.est==e)&(sq.carga==c)]; x=gm_ci(d.ts1.values); y=m_ci(d.cont_rms.values)
        ax.errorbar(x[0],y[0],xerr=[[x[0]-x[1]],[x[2]-x[0]]],yerr=[[y[0]-y[1]],[y[2]-y[0]]],fmt=MK[e],ms=5,color=COL[e],mfc=COL[e] if c=="con" else "white",mec=COL[e],elinewidth=0.8,capsize=0,zorder=3)
ax.set_xscale("log"); ax.xaxis.set_major_locator(FixedLocator([0.1,0.2,0.5,1])); ax.xaxis.set_minor_locator(NullLocator()); ax.xaxis.set_major_formatter(FuncFormatter(lambda v,p:"%g"%v))
ax.set_xlabel("Settling time to ±1 mm (s)"); ax.set_ylabel("Contour error RMS (mm)"); ax.set_ylim(0,8.2); ax.grid(True); ax.set_axisbelow(True)
ax.set_title("Square: accuracy vs settling",loc="left"); ax.annotate("better",xy=(0.075,0.25),xytext=(0.13,0.75),fontsize=7,color=MUTED,arrowprops=dict(arrowstyle="->",color=MUTED,lw=0.7)); panel(ax,"a")
# b: FF x IMU en contorno del cuadrado
ax=fig.add_subplot(gs[1])
for imu,ls in ((0,"-"),(1,"--")):
    ys=[m_ci(sq[(sq.FF==ff)&(sq.IMU==imu)].cont_rms.values) for ff in (0,1)]
    ax.errorbar([0,1],[y[0] for y in ys],yerr=[[y[0]-y[1] for y in ys],[y[2]-y[0] for y in ys]],color=INK,ls=ls,marker="o" if imu==0 else "^",ms=4.5,mfc="white" if imu==0 else INK,elinewidth=0.8,capsize=2,lw=1.0)
    ax.text(1.06,ys[1][0],"IMU on" if imu else "IMU off",va="center",fontsize=7)
ax.set_xticks([0,1]); ax.set_xticklabels(["FF off","FF on"]); ax.set_xlim(-0.25,1.45); ax.set_ylim(0,7.6)
ax.set_ylabel("Contour error RMS (mm)"); ax.set_title("Square: FF × IMU interaction",loc="left"); ax.grid(axis="y"); ax.set_axisbelow(True); panel(ax,"b")
# c: carga por estrategia, transferencia ts1
ax=fig.add_subplot(gs[2])
for k,e in enumerate("ABCD"):
    ys=[gm_ci(tr[(tr.est==e)&(tr.carga==c)].ts1.values) for c in ("sin","con")]
    xx=np.array([0,1])+(k-1.5)*0.04
    ax.errorbar(xx,[y[0] for y in ys],yerr=[[y[0]-y[1] for y in ys],[y[2]-y[0] for y in ys]],color=COL[e],marker=MK[e],ms=4.5,elinewidth=0.8,capsize=0,lw=1.1)
ax.set_yscale("log"); logticks(ax,[0.01,0.02,0.05,0.1,0.2,0.5])
ax.set_xticks([0,1]); ax.set_xticklabels(["0 g","101 g"]); ax.set_xlim(-0.3,1.3)
ax.set_ylabel("Settling time to ±1 mm (s)"); ax.set_title("Transfer: load sensitivity",loc="left"); ax.grid(axis="y"); ax.set_axisbelow(True); panel(ax,"c")
h=[Line2D([],[],color=COL[e],marker=MK[e],ms=4,lw=1.2,label=NOM[e].replace("  "," ")) for e in "ABCD"]
h+=[Line2D([],[],marker="o",ls="",ms=4,mfc="white",mec=MUTED,label="0 g"),Line2D([],[],marker="o",ls="",ms=4,mfc=MUTED,mec=MUTED,label="101 g")]
fig.legend(handles=h,loc="lower center",ncol=6,frameon=False,bbox_to_anchor=(0.5,-0.01),handlelength=1.6,columnspacing=1.1)
fig.subplots_adjust(bottom=0.22,top=0.9,left=0.075,right=0.985)
fig.savefig(os.path.join(FIGS,"fig6_compromisos.png")); fig.savefig(os.path.join(FIGS,"fig6_compromisos.pdf"))
