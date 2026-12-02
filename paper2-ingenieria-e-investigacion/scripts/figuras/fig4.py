import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rutas import *
import sys,glob,pickle; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from estilo import *
import numpy as np, pandas as pd, matplotlib.pyplot as plt
df=pd.read_csv(os.path.join(RES,"metricas_corrida.csv")); sq=df[df.tarea=="Cuadrado"]
fig=plt.figure(figsize=(17.5*CM,7.2*CM)); gs=fig.add_gridspec(1,3,width_ratios=[1.15,1,1],wspace=0.42)
ax=fig.add_subplot(gs[0])
for f in sorted(glob.glob(os.path.join(CACHE,"corridas","*.pkl"))):
    r=pickle.load(open(f,"rb")); d=r["dis"]
    if d and d.get("bloque")=="13":
        s=(r["tv"]>0)&(r["tv"]<6.2); e=d["estrategia"]; ax.plot(r["xv"][s],r["yv"][s],color=COL[e],lw=1.0,zorder=3 if e in "BD" else 2)
ax.plot([25,125,125,25,25],[240,240,140,140,240],color=INK,ls=(0,(3,2)),lw=0.8,zorder=4)
ax.set_aspect("equal"); ax.set_xlim(10,140); ax.set_ylim(122,252); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
ax.set_title("Measured path, block 13 (0 g)",loc="left")
for e,(x,y) in {"A":(117,128),"C":(131,150),"B":(60,145),"D":(40,232)}.items(): pass
ax.annotate("commanded",(46,226),color=INK,fontsize=7); panel(ax,"a")
def dots(ax,met,ylab,titulo,log=False):
    xs=[];lab=[]
    for k,e in enumerate("ABCD"):
        for j,c in enumerate(("sin","con")):
            v=sq[(sq.est==e)&(sq.carga==c)][met].values; x=k*1.0+(j-0.5)*0.36
            jit=np.linspace(-0.06,0.06,len(v))
            ax.scatter(x+jit,v,s=12,marker=MK[e],facecolor=COL[e] if c=="con" else "white",edgecolor=COL[e],linewidth=0.9,zorder=3)
            m=np.exp(np.log(v).mean()) if log else v.mean(); ax.plot([x-0.13,x+0.13],[m,m],color=INK,lw=1.1,zorder=4)
    ax.set_xticks(range(4)); ax.set_xticklabels(["A","B","C","D"]); ax.set_ylabel(ylab); ax.set_title(titulo,loc="left")
    if log: ax.set_yscale("log"); logticks(ax,[0.05,0.1,0.2,0.5,1,2])
    ax.grid(axis="y"); ax.set_axisbelow(True)
ax=fig.add_subplot(gs[1]); dots(ax,"cont_rms","Contour error RMS (mm)","Contour error"); ax.set_ylim(0,None); panel(ax,"b")
ax=fig.add_subplot(gs[2]); dots(ax,"ts1","Settling time to ±1 mm (s)","Settling at the final corner",log=True); panel(ax,"c")
from matplotlib.lines import Line2D
h=[Line2D([],[],color=COL[e],marker=MK[e],ms=4,lw=1.2,label=NOM[e].replace("  "," ")) for e in "ABCD"]
h+=[Line2D([],[],marker="o",ls="",ms=4,mfc="white",mec=MUTED,label="0 g"),Line2D([],[],marker="o",ls="",ms=4,mfc=MUTED,mec=MUTED,label="101 g"),Line2D([],[],color=INK,lw=1.1,label="mean (geometric in c)")]
fig.legend(handles=h,loc="lower center",ncol=7,frameon=False,bbox_to_anchor=(0.5,-0.01),handlelength=1.6,columnspacing=1.1)
fig.subplots_adjust(bottom=0.2,top=0.9,left=0.075,right=0.99)
fig.savefig(os.path.join(FIGS,"fig4_cuadrado.png")); fig.savefig(os.path.join(FIGS,"fig4_cuadrado.pdf"))
