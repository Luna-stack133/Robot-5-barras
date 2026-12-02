import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rutas import *
import sys,glob,pickle; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from estilo import *
import numpy as np, pandas as pd, matplotlib.pyplot as plt
from matplotlib.lines import Line2D
df=pd.read_csv(os.path.join(RES,"metricas_corrida.csv")); tr=df[df.tarea=="Transferencia"]
fig=plt.figure(figsize=(17.5*CM,7.2*CM)); gs=fig.add_gridspec(1,3,width_ratios=[1.25,1,1],wspace=0.42)
ax=fig.add_subplot(gs[0])
import modelo5b as m5
def fk(q1,q2): return np.array([m5.fk(a,b)[2] for a,b in zip(np.radians(q1),np.radians(q2))])*1000.0
u=np.array([150,70.]); u/=np.linalg.norm(u)
for f in sorted(glob.glob(os.path.join(CACHE,"corridas","*.pkl"))):
    r=pickle.load(open(f,"rb")); d=r["dis"]
    if d and d.get("bloque")=="15":
        a=np.genfromtxt(glob.glob(os.path.join(DATOS,"S7","lecturas",r["name"],"imu.csv"))[0],delimiter=",",names=True)
        Pp=fk(a["q1_plan_deg"],a["q2_plan_deg"]); t=a["t_s"]
        en=np.hypot(Pp[:,0]-150,Pp[:,1]-250)<0.05; llega=np.where(en[1:]&~en[:-1])[0]+1
        te=t[llega[2]]          # tercera llegada a (150, 250)
        tv=r["tv"]-te; s=(tv>-0.35)&(tv<1.6); e=d["estrategia"]
        P=np.column_stack([r["xv"][s]-150,r["yv"][s]-250]); ax.plot(tv[s],P@u,color=COL[e],lw=1.1)
ax.axhspan(-1,1,color="#f0f0f0",zorder=0); ax.axhline(0,color=INK,lw=0.6)
ax.axvline(0,color=MUTED,lw=0.6,ls=(0,(2,2))); ax.set_xlim(-0.35,1.6); ax.set_ylim(-6,4); ax.set_xlabel("Time from the planned arrival (s)"); ax.set_ylabel("Error along the path (mm)")
ax.text(1.55,1.15,"±1 mm",ha="right",fontsize=7,color=MUTED); ax.set_title("Third arrival at (150, 250), block 15 (0 g)",loc="left"); panel(ax,"a")
def dots(ax,met,ylab,titulo,log=False):
    for k,e in enumerate("ABCD"):
        for j,c in enumerate(("sin","con")):
            v=tr[(tr.est==e)&(tr.carga==c)][met].values.clip(1/60); x=k+(j-0.5)*0.36; jit=np.linspace(-0.06,0.06,len(v))
            ax.scatter(x+jit,v,s=12,marker=MK[e],facecolor=COL[e] if c=="con" else "white",edgecolor=COL[e],linewidth=0.9,zorder=3)
            m=np.exp(np.log(v).mean()) if log else v.mean(); ax.plot([x-0.13,x+0.13],[m,m],color=INK,lw=1.1,zorder=4)
    ax.set_xticks(range(4)); ax.set_xticklabels(list("ABCD")); ax.set_ylabel(ylab); ax.set_title(titulo,loc="left")
    if log: ax.set_yscale("log"); logticks(ax,[0.02,0.05,0.1,0.2,0.5,1])
    ax.grid(axis="y"); ax.set_axisbelow(True)
ax=fig.add_subplot(gs[1]); dots(ax,"sobrepaso","Overshoot (mm)","Overshoot after the stop"); ax.set_ylim(0,None); panel(ax,"b")
ax=fig.add_subplot(gs[2]); dots(ax,"ts05","Settling time to ±0.5 mm (s)","Fine settling",log=True); panel(ax,"c")
h=[Line2D([],[],color=COL[e],marker=MK[e],ms=4,lw=1.2,label=NOM[e].replace("  "," ")) for e in "ABCD"]
h+=[Line2D([],[],marker="o",ls="",ms=4,mfc="white",mec=MUTED,label="0 g"),Line2D([],[],marker="o",ls="",ms=4,mfc=MUTED,mec=MUTED,label="101 g"),Line2D([],[],color=INK,lw=1.1,label="mean (geometric in c)")]
fig.legend(handles=h,loc="lower center",ncol=7,frameon=False,bbox_to_anchor=(0.5,-0.01),handlelength=1.6,columnspacing=1.1)
fig.subplots_adjust(bottom=0.2,top=0.9,left=0.075,right=0.99)
fig.savefig(os.path.join(FIGS,"fig5_transferencia.png")); fig.savefig(os.path.join(FIGS,"fig5_transferencia.pdf"))
