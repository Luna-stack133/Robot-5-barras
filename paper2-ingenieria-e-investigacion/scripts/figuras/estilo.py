import matplotlib as mpl
mpl.rcParams.update({"font.family":"Liberation Sans","font.size":8,"axes.titlesize":8.5,"axes.labelsize":8,"xtick.labelsize":7.5,"ytick.labelsize":7.5,
 "legend.fontsize":7.5,"axes.spines.top":False,"axes.spines.right":False,"axes.linewidth":0.6,"xtick.major.width":0.6,"ytick.major.width":0.6,
 "axes.edgecolor":"#444444","axes.labelcolor":"#222222","xtick.color":"#444444","ytick.color":"#444444","text.color":"#222222",
 "grid.color":"#e6e6e6","grid.linewidth":0.5,"axes.grid":False,"savefig.dpi":300,"figure.dpi":150,"pdf.fonttype":42,"lines.linewidth":1.2})
COL={"A":"#257de0","B":"#f47230","C":"#00b894","D":"#f2a600"}
MK={"A":"o","B":"s","C":"^","D":"D"}
NOM={"A":"A  baseline","B":"B  feedforward","C":"C  IMU damping","D":"D  FF + IMU"}
INK="#222222"; MUTED="#777777"
CM=1/2.54
def panel(ax,letra,dx=-0.13): ax.text(dx,1.04,letra,transform=ax.transAxes,fontsize=10,fontweight="bold",va="bottom")
from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator
def logticks(ax,ticks):
    ax.yaxis.set_major_locator(FixedLocator(ticks)); ax.yaxis.set_minor_locator(NullLocator())
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v,p: ("%g"%v)))
