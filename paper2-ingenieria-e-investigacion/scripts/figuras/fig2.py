import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rutas import *
import sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from estilo import *
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
fig,ax=plt.subplots(figsize=(17.5*CM,7.6*CM)); ax.set_xlim(0,100); ax.set_ylim(0,44); ax.axis("off")
def caja(x,y,w,h,titulo,sub="",fc="white",ec=INK,lw=0.8,ls="-"):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.25,rounding_size=0.8",fc=fc,ec=ec,lw=lw,ls=ls))
    ax.text(x+w/2,y+h/2+(1.4 if sub else 0),titulo,ha="center",va="center",fontsize=7.4,fontweight="bold")
    if sub: ax.text(x+w/2,y+h/2-1.8,sub,ha="center",va="center",fontsize=6.4,color="#333333")
def flecha(p,q,txt="",dx=0,dy=1.0,c=INK,ls="-",rad=0):
    ax.annotate("",xy=q,xytext=p,arrowprops=dict(arrowstyle="-|>",color=c,lw=0.9,ls=ls,mutation_scale=8,connectionstyle="arc3,rad=%g"%rad))
    if txt: ax.text((p[0]+q[0])/2+dx,(p[1]+q[1])/2+dy,txt,ha="center",va="bottom",fontsize=6.4,color="#333333")
FFc="#fde6d9"; IMc="#d4f3ea"; ECc="#eef4fc"
caja(1,28,15,9,"Planner","Cartesian profile → IK\n250 Hz, 12 ms lead")
caja(21,28,17,9,"Feedforward (B, D)","$q_{plan}(t+\\tau)+K^{-1}[M\\ddot q+C\\dot q$\n$+B(1-f_f)\\dot q]$, clip ±10°",fc=FFc,ec=COL["B"])
ax.add_patch(plt.Circle((43,32.5),2.0,fc="white",ec=INK,lw=0.8)); ax.text(43,32.5,"Σ",ha="center",va="center",fontsize=8)
caja(48,28,15,9,"STEP/DIR pulses","emitted angle $q_c$")
caja(68,28,15,9,"iHSV57 servos","internal P/PI loops\nno torque access")
caja(87,28,12,9,"Five-bar","$q_1, q_2 \\rightarrow E(x, y)$")
caja(68,6,15,9,"BNO055 IMU","right distal, 100 Hz\ngz, ax, ay",fc=ECc,ec=COL["A"])
caja(44,6,19,9,"EKF (7 states)","$q,\\ \\dot q,\\ d\\ (2),\\ b_g$\ninput $q_c$ delayed by $\\tau$",fc=ECc,ec=COL["A"])
caja(21,6,18,9,"Damping law (C, D)","$\\Delta q=-K^{-1}D\\,\\mathrm{dz}(\\hat\\omega-\\dot q_{ref})$\nwash-out 1 s, clip ±1°",fc=IMc,ec=COL["C"])
caja(1,6,15,9,"Safety logic","IMU watchdog, EKF\ndivergence → shadow",fc="#f4f4f4",ec=MUTED)
flecha((16.3,32.5),(20.7,32.5)); flecha((38.3,32.5),(40.9,32.5)); flecha((45.1,32.5),(47.7,32.5)); flecha((63.3,32.5),(67.7,32.5),"",); flecha((83.3,32.5),(86.7,32.5))
flecha((93,27.7),(83.5,13),"distal rotation",dx=8,dy=-1,rad=-0.15)
flecha((67.7,10.5),(63.3,10.5)); ax.text(65.5,4.2,"$y=[g_z,a_x,a_y]$",ha="center",fontsize=6.4,color="#333333")
flecha((55.5,27.7),(55.5,15.3),"$q_c$",dx=2.2,dy=0)
flecha((43.7,10.5),(39.3,10.5),"$\\hat\\omega$",dy=0.6)
flecha((30,15.3),(41.6,30.8),"$\\Delta q$",dx=-2.5,dy=0,c=COL["C"])
flecha((16.3,10.5),(20.7,10.5),"",c=MUTED,ls="--")
ax.text(8.5,3.3,"CTL_OFF forces $\\Delta q=0$",ha="center",fontsize=6.3,color=MUTED)
caja(60,39.2,39,4.3,"","",fc="white",ec=MUTED,ls="--",lw=0.7)
ax.text(79.5,41.35,"Independent reference: 60 fps video of a 20 mm marker",ha="center",va="center",fontsize=6.6,color="#333333")
ax.annotate("",xy=(93,39.0),xytext=(93,37.4),arrowprops=dict(arrowstyle="-",color=MUTED,lw=0.7,ls="--"))
ax.text(1,41.3,"Strategies: A = neither block · B = feedforward · C = damping law · D = both",fontsize=6.8,va="center")
fig.subplots_adjust(left=0.01,right=0.99,top=0.99,bottom=0.01)
fig.savefig(os.path.join(FIGS,"fig2_arquitectura.png")); fig.savefig(os.path.join(FIGS,"fig2_arquitectura.pdf"))
