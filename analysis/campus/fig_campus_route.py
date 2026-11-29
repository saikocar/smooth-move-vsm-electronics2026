"""Figure of the article: test route around the roundabout on the university campus and the handover locations (2026-11-07; replaced on 2026-11-08 by the route of the laps in Table 4).
Input: sil/route/sentankei_smooth_move_mgrs_loop26_b120.csv (route with start and end moved to the straight road on the south side and handover B placed inside the roundabout circle; includes fusion_select and localizer_change_trigger). Output: paper/figs/campus_route.pdf"""
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, numpy as np, pandas as pd, os
HERE=os.path.dirname(os.path.abspath(__file__)); OUT=os.path.join(HERE,'../../paper/figs/campus_route.pdf')
SRC=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sil', 'route', 'sentankei_smooth_move_mgrs_loop26_b120.csv')
plt.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','Nimbus Roman','DejaVu Serif'],'font.size':8,
    'axes.labelsize':8,'legend.fontsize':7,'xtick.labelsize':7,'ytick.labelsize':7,'axes.linewidth':0.6,'savefig.bbox':'tight','savefig.pad_inches':0.02})
d=pd.read_csv(SRC); x=d.x.values-d.x.min(); y=d.y.values-d.y.min()
s=np.r_[0,np.cumsum(np.hypot(np.diff(x),np.diff(y)))]
fs=d.fusion_select.values; tr=d.localizer_change_trigger.values
GN='#2a78d6'; ND='#eb6834'
fig,ax=plt.subplots(figsize=(3.4,3.3))
def runs(mask):
    idx=np.where(mask)[0]
    return [r for r in np.split(idx,np.where(np.diff(idx)>1)[0]+1) if len(r)]
first=True
for r in runs((fs==1)|(fs==21)):
    r=np.r_[r,r[-1]+1] if r[-1]+1<len(x) else r; ax.plot(x[r],y[r],color=GN,lw=2.2,label='GNSS' if first else None); first=False
first=True
for r in runs((fs==0)|(fs==20)):
    r=np.r_[r,r[-1]+1] if r[-1]+1<len(x) else r; ax.plot(x[r],y[r],color=ND,lw=2.2,label='LiDAR/NDT' if first else None); first=False
for v,lab,dx,dy,ha in ((1,'Handover A\n(LiDAR/NDT$\\to$GNSS,\nstraight)',-10,0,'right'),(0,'Handover B\n(GNSS$\\to$LiDAR/NDT,\narc of the roundabout)',-4,-26,'center')):
    i=np.where(tr==v)[0]; ax.plot(x[i],y[i],color='k',lw=4.5,solid_capstyle='butt')
    ax.annotate(lab,(x[i[0]],y[i[0]]),xytext=(dx,dy),textcoords='offset points',ha=ha,va='center',fontsize=6.5)
ax.plot(x[0],y[0],'s',color='k',ms=4); ax.annotate('Start/end',(x[0],y[0]),xytext=(6,-8),textcoords='offset points',fontsize=6.5)
for f in (0.08,0.45,0.85):
    i=int(f*len(x)); ax.annotate('',(x[i+3],y[i+3]),(x[i],y[i]),arrowprops=dict(arrowstyle='-|>',color='k',lw=0.8,mutation_scale=8))
ax.set_aspect('equal'); ax.set_xlabel('East [m]'); ax.set_ylabel('North [m]'); ax.grid(alpha=0.3,lw=0.4)
ax.legend(loc='upper left',frameon=False); ax.set_xlim(-28,62)
fig.savefig(OUT); print('wrote',OUT,'length %.0f m'%s[-1])
