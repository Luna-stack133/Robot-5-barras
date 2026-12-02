import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rutas import *
import sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from estilo import *
import numpy as np, matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch
fig=plt.figure(figsize=(17.5*CM,7.4*CM)); gs=fig.add_gridspec(1,2,width_ratios=[1,1.05],wspace=0.62)
ax=fig.add_subplot(gs[0]); ax.set_aspect("equal")
L1=L4=120; L2=L3=180; D=150
E=np.array([75.,215.])
def codo(base,Lp,Ld,E,signo):
    d=np.hypot(*(E-base)); a=(Lp**2-Ld**2+d**2)/(2*d); h=np.sqrt(Lp**2-a**2); u=(E-base)/d; n=np.array([-u[1],u[0]])
    return base+a*u+signo*h*n
A1=np.array([0,0.]); A2=np.array([D,0.]); B1=codo(A1,L1,L2,E,+1); B2=codo(A2,L4,L3,E,-1)
G="#9a9a9a"
ax.plot([-25,175],[0,0],color=G,lw=0.8)
for p,q,lw,c in ((A1,B1,3.2,"#555555"),(A2,B2,3.2,"#555555"),(B1,E,2.4,"#888888"),(B2,E,2.4,"#888888")): ax.plot([p[0],q[0]],[p[1],q[1]],color=c,lw=lw,solid_capstyle="round",zorder=3)
for p in (A1,A2): ax.add_patch(Circle(p,5,fc="white",ec=INK,lw=0.9,zorder=4))
for p in (B1,B2): ax.add_patch(Circle(p,3.5,fc="white",ec=INK,lw=0.8,zorder=4))
ax.add_patch(Circle(E,6,fc=INK,ec=INK,zorder=5))
# IMU en el distal derecho a 33.5 mm del efector
u=(B2-E)/np.hypot(*(B2-E)); I=E+33.5*u
ax.add_patch(FancyBboxPatch((I[0]-6,I[1]-4),12,8,boxstyle="round,pad=0.5",fc=COL["A"],ec="none",zorder=6))
ax.annotate("BNO055 IMU\n(gz, ax, ay)",xy=I,xytext=(190,160),fontsize=6.8,color=INK,arrowprops=dict(arrowstyle="-",color=MUTED,lw=0.6),ha="center")
# tareas
ax.plot([25,125,125,25,25],[240,240,140,140,240],color=COL["B"],lw=0.9,ls=(0,(3,2)),zorder=2)
th=np.linspace(0,2*np.pi,200); ax.plot(75+50*np.cos(th),190+50*np.sin(th),color=COL["C"],lw=0.8,ls=(0,(1,1.5)),zorder=2)
for p in ((0,180),(150,250)): ax.plot(*p,marker="x",color=COL["D"],ms=6,mew=1.4,zorder=6)
ax.annotate("",xy=(150,250),xytext=(0,180),arrowprops=dict(arrowstyle="<->",color=COL["D"],lw=0.9),zorder=2)
ax.text(-30,180,"pick\n(0, 180)",ha="right",va="center",fontsize=6.8); ax.text(178,238,"place\n(150, 250)",ha="left",va="center",fontsize=6.8)
ax.text(75,245,"square 100 mm",ha="center",fontsize=6.6,color=COL["B"]); ax.text(75,134,"circle r = 50 mm",ha="center",va="top",fontsize=6.6,color=COL["C"])
ax.text(A1[0],-12,"motor 1\n$q_1$",ha="center",va="top",fontsize=6.8); ax.text(A2[0],-12,"motor 2\n$q_2$",ha="center",va="top",fontsize=6.8)
ax.text(B1[0]-6,B1[1],"$L_1$=120",ha="right",fontsize=6.4,color=MUTED); ax.text(B2[0]+6,B2[1],"$L_4$=120",ha="left",fontsize=6.4,color=MUTED)
ax.text(75,8,"D = 150 mm",ha="center",fontsize=6.4,color=MUTED); ax.text(E[0]-12,E[1]+4,"E",fontsize=7.5,fontweight="bold",ha="right")
ax.set_xlim(-70,215); ax.set_ylim(-45,290); ax.axis("off"); ax.set_title("X-Y five-bar subsystem and test tasks",loc="left"); panel(ax,"a")
# b: cadena de latencias
ax=fig.add_subplot(gs[1])
filas=[("Planner tick\n(IK, 250 Hz)",0,4,"bound"),("IMU sample + EKF\n(100 Hz, compute ≤ 1.9 ms)",0,11.9,"bound"),
       ("Servo, motor 2\n(pulse → motion)",22.9,(21.6,26.6),"meas"),("Servo, motor 1\n(pulse → motion)",29.8,(28.2,31.3),"meas")]
ys=[]; labs=[]
for k,(lab,v,ext,tipo) in enumerate(filas):
    y=len(filas)-1-k; ys.append(y); labs.append(lab)
    if tipo=="bound":
        ax.barh(y,ext,left=0,height=0.45,color="#dfe9f7",edgecolor=COL["A"],lw=0.8); ax.text(ext+0.6,y,"≤ %g ms"%ext,va="center",fontsize=7)
    else:
        ax.plot([ext[0],ext[1]],[y,y],color=INK,lw=1.4); ax.plot(v,y,"o",color=INK,ms=5); ax.text(ext[1]+0.8,y,"%.1f ms"%v,va="center",fontsize=7)
ax.axvline(25.7,color=COL["B"],lw=1.0,ls=(0,(4,2))); ax.text(25.9,3.5,"identified τ\n= 25.7 ms",color=INK,fontsize=6.8,va="center")
ax.set_ylim(-0.6,3.9); ax.set_xlim(0,40); ax.set_yticks(ys); ax.set_yticklabels(labs,fontsize=7); ax.tick_params(axis="y",length=0)
ax.set_xlabel("Delay (ms)"); ax.set_title("Latency chain",loc="left"); ax.grid(axis="x"); ax.set_axisbelow(True); panel(ax,"b",-0.5)
ax.text(1.0,-0.2,"bars: design bounds · dots: LED test, 240 fps, median and IQR of 20 steps",transform=ax.transAxes,ha="right",va="top",fontsize=6.4,color=MUTED)
fig.subplots_adjust(bottom=0.2,top=0.9,left=0.02,right=0.985)
fig.savefig(os.path.join(FIGS,"fig1_plataforma.png")); fig.savefig(os.path.join(FIGS,"fig1_plataforma.pdf"))
