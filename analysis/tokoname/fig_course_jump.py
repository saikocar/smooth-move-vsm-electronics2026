"""Draws Figure 5 (route and handover locations) and Figure 7 (step at each handover) with the same naming as Table 3 (2026-11-07).
Naming: entry (GNSS->LiDAR/NDT) and exit (LiDAR/NDT->GNSS) of the first and second LiDAR/NDT sections (under the elevated structure), runs 1-5.
The workbook number seg (1-10, see load.py): odd = first section, even = second section, run = (seg+1)//2 (checked against Table 3).
Usage: cd analysis && python3 fig_course_jump.py"""
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, numpy as np, pandas as pd, os
from route import ids, xy, SW
HERE=os.path.dirname(os.path.abspath(__file__)); OUT=os.path.join(HERE,'../paper/figs/')
plt.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','Nimbus Roman','DejaVu Serif'],
    'font.size':8,'axes.labelsize':8,'legend.fontsize':7,'xtick.labelsize':7,'ytick.labelsize':7,
    'axes.linewidth':0.6,'savefig.dpi':300,'savefig.bbox':'tight','savefig.pad_inches':0.02,'mathtext.fontset':'stix'})
CN='#eb6834'; CR='#b0afaa'; CK='#52514e'; CS='#1baf7a'

# ---- Figure 5: route
fig,ax=plt.subplots(figsize=(4.6,3.6))
x0,y0=xy[:,0].min(),xy[:,1].min(); P=xy-[x0,y0]
ax.plot(P[:,0],P[:,1],color=CR,lw=1.4,label='GNSS used')
for k,(a,b) in SW.items():
    m=(ids>=a)&(ids<=b); ax.plot(P[m,0],P[m,1],color=CN,lw=3,label='LiDAR/NDT used (under the elevated railway)' if k=='A' else None)
name={'A':'First LiDAR section','B':'Second LiDAR section'}
off={('A','in'):(-8,6,'right'),('A','out'):(8,-10,'left'),('B','in'):(8,-4,'left'),('B','out'):(8,4,'left')}
for k,(a,b) in SW.items():
    for wp,io in ((a,'in'),(b,'out')):
        j=np.argmin(np.abs(ids-wp)); ax.plot(*P[j],'o',ms=5,mfc='white',mec='k',mew=0.9,zorder=5)
        dx,dy,ha=off[(k,io)]
        txt=f"{name[k]}, {'entrance' if io=='in' else 'exit'}\n({'GNSS→LiDAR/NDT' if io=='in' else 'LiDAR/NDT→GNSS'})"
        ax.annotate(txt,P[j],xytext=(dx,dy),textcoords='offset points',fontsize=6.5,ha=ha,va='center')
# direction of travel
L=len(P)
for f in (0.08,0.30,0.55,0.80):
    i=int(f*L); d=P[i+5]-P[i]; d=d/np.hypot(*d)*1
    ax.annotate('',P[i]+d*25,P[i],arrowprops=dict(arrowstyle='-|>',color=CK,lw=0.8,mutation_scale=8))
ax.plot(*P[0],'s',ms=4,color='k'); ax.annotate('Start',P[0],xytext=(5,2),textcoords='offset points',fontsize=6.5)
ax.set_aspect('equal'); ax.set_xlabel('East [m]'); ax.set_ylabel('North [m]')
ax.grid(alpha=0.3,lw=0.4); ax.legend(loc='upper left',frameon=False,fontsize=6.5)
ax.set_xlim(-330,P[:,0].max()+260)
fig.savefig(OUT+'course.pdf'); plt.close(fig)

# ---- Figure 7: steps (same order as Table 3: runs 1-5 for each location)
T=pd.read_csv(os.path.join(HERE,'event_metrics.csv'))
T['run']=(T.seg+1)//2; T['sec']=np.where(T.seg%2==1,'First','Second')
groups=[('First','G->N','First section\nentrance'),('First','N->G','First section\nexit'),
        ('Second','G->N','Second section\nentrance'),('Second','N->G','Second section\nexit')]
fig,ax=plt.subplots(figsize=(4.6,2.0)); xt=[]; xl=[]; xc=[]
for g,(sec,kind,lab) in enumerate(groups):
    S=T[(T.sec==sec)&(T.kind==kind)].sort_values('run')
    x=g*6+np.arange(5)
    ax.bar(x-0.2,np.abs(S.jump_hard_cm),0.38,color=CR,label='Without compensation ($|\\Delta d_{\\mathrm{pre}}|$)' if g==0 else None)
    ax.bar(x+0.2,np.abs(S.jump_seen_cm),0.38,color=CS,label='With VSM' if g==0 else None)
    xt+=list(x); xl+=[str(r) for r in S.run]; xc.append((x.mean(),lab))
ax.set_xticks(xt); ax.set_xticklabels(xl,fontsize=6)
for xm,lab in xc: ax.text(xm,-3.2,lab,ha='center',va='top',fontsize=6.5)
ax.text(-1.2,-1.1,'Run',ha='right',va='top',fontsize=6)
ax.set_ylabel('Pose step seen by\nthe controller [cm]'); ax.set_ylim(0,14); ax.grid(axis='y',alpha=0.3,lw=0.4)
ax.legend(frameon=False,fontsize=6.5,loc='upper right',ncol=2)
fig.savefig(OUT+'jump_bars.pdf'); plt.close(fig)
print('ok')
