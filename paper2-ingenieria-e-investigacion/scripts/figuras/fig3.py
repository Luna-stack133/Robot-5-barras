import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rutas import *
import sys,glob,json,pickle,csv; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from estilo import *
import numpy as np, matplotlib.pyplot as plt
from matplotlib.lines import Line2D
S=pickle.load(open(os.path.join(CACHE,"s5_series.pkl"),"rb"))
PUL="#8a8a8a"; EKF="#257de0"
fig=plt.figure(figsize=(17.5*CM,6.6*CM)); gs=fig.add_gridspec(1,3,width_ratios=[1.35,1,1],wspace=0.42)
ax=fig.add_subplot(gs[0]); r=[x for x in S if x["nombre"].startswith("Figura: Cuadrado") and x["carga"]==0][0]
t0=r["tt"][np.argmax(r["e_pul"]>r["e_pul"][:50].mean()+1.5)]-0.3
ax.plot(r["tt"]-t0,r["e_pul"],color=PUL,lw=1.0,label="Commanded pulses only"); ax.plot(r["tt"]-t0,r["e_ekf"],color=EKF,lw=1.1,label="EKF estimate")
ax.set_xlim(0,2.6); ax.set_ylim(0,32); ax.set_xlabel("Time from motion onset (s)"); ax.set_ylabel("Position error vs video (mm)")
ax.set_title("Square 200/2000, shadow mode (0 g)",loc="left"); ax.legend(frameon=False,loc="upper left",ncol=2,columnspacing=1.0,handlelength=1.4,fontsize=7); ax.grid(axis="y"); ax.set_axisbelow(True); panel(ax,"a")
ax=fig.add_subplot(gs[1])
for k,x in enumerate(S):
    p,e=np.sqrt(np.mean(x["e_pul"]**2)),np.sqrt(np.mean(x["e_ekf"]**2))
    mk="s" if "Cuadrado" in x["nombre"] else ("o" if "rculo" in x["nombre"] else "^")
    fc="white" if x["carga"]==0 else EKF
    ax.plot([0,1],[p,e],color="#c9c9c9",lw=0.8,zorder=1)
    ax.scatter([0],[p],marker=mk,s=18,facecolor="white" if x["carga"]==0 else PUL,edgecolor=PUL,zorder=3); ax.scatter([1],[e],marker=mk,s=18,facecolor=fc,edgecolor=EKF,zorder=3)
ax.set_xticks([0,1]); ax.set_xticklabels(["Pulses\nonly","EKF"]); ax.set_xlim(-0.35,1.35); ax.set_ylim(0,9)
ax.set_ylabel("RMS error vs video (mm)"); ax.set_title("Seven validation runs",loc="left"); ax.grid(axis="y"); ax.set_axisbelow(True); panel(ax,"b")
h=[Line2D([],[],marker=m,ls="",mfc="white",mec=MUTED,ms=4,label=l) for m,l in (("s","square"),("o","circle"),("^","transfer"))]+[Line2D([],[],marker="o",ls="",mfc=MUTED,mec=MUTED,ms=4,label="101 g")]
ax.legend(handles=h,frameon=False,loc="upper right",fontsize=6.5,handletextpad=0.2,borderaxespad=0.1)
# c: golpes con alfa
ax=fig.add_subplot(gs[2]); L=os.path.join(DATOS,"S5","lecturas")
for d in sorted(glob.glob(L+"/*Golpes*")):
    a=np.genfromtxt(d+"/imu.csv",delimiter=",",names=True); al=json.load(open(d+"/info.json"))["correccion_imu"]["alfa"]
    t=a["t_s"]; g=a["gz"]-np.median(a["gz"]); pk=[];k=0
    while k<len(g):
        if abs(g[k])>15: j=k+np.argmax(np.abs(g[k:k+10])); pk.append(j); k=j+100
        else: k+=1
    st=[]
    for j in pk:
        w=np.abs(g[j:j+150]); idx=np.where(w>0.1*abs(g[j]))[0]; st.append(t[j+idx[-1]]-t[j] if len(idx) else 0)
    st=np.array(st)*1000; x=al+np.linspace(-0.012,0.012,len(st))
    ax.scatter(x,st,s=12,facecolor="white",edgecolor=EKF,zorder=3); ax.plot([al-0.025,al+0.025],[np.median(st)]*2,color=INK,lw=1.2,zorder=4)
ax.set_xticks([0,0.1,0.2,0.3]); ax.set_xlabel("Damping gain α"); ax.set_ylabel("Decay to 10 % of the peak (ms)"); ax.set_ylim(0,None)
ax.set_title("Tap response vs α",loc="left"); ax.grid(axis="y"); ax.set_axisbelow(True); panel(ax,"c")
fig.subplots_adjust(bottom=0.2,top=0.88,left=0.065,right=0.985)
fig.savefig(os.path.join(FIGS,"fig3_estimador.png")); fig.savefig(os.path.join(FIGS,"fig3_estimador.pdf"))

print("medianas golpes")
