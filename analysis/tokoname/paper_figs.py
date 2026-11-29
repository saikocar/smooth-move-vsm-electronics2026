"""Figures for the article. Based on the single-column width (3.5 in) of a two-column IEEE layout."""
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from load import *; from route import *; from events import switch_times
from event_metrics import T
from mpc_sim import *
plt.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','Nimbus Roman','DejaVu Serif'],
    'font.size':8,'axes.labelsize':8,'legend.fontsize':7,'xtick.labelsize':7,'ytick.labelsize':7,
    'axes.linewidth':0.6,'lines.linewidth':1.0,'axes.grid':True,'grid.alpha':0.3,'grid.linewidth':0.4,
    'savefig.dpi':300,'savefig.bbox':'tight','savefig.pad_inches':0.02,'mathtext.fontset':'stix'})
CG='#2a78d6'; CN='#eb6834'; CK='#52514e'; CS='#1baf7a'; CV='#4a3aa7'
OUT='../paper/figs/'; import os; os.makedirs(OUT,exist_ok=True)
D=load_all(); V=29/3.6

# Fig: course
fig,ax=plt.subplots(figsize=(3.5,2.6))
x0,y0=xy[:,0].min(),xy[:,1].min()
ax.plot(xy[:,0]-x0,xy[:,1]-y0,color='#b0afaa',lw=1.2,label='Route (GNSS)')
for k,(a,b) in SW.items():
    m=(ids>=a)&(ids<=b); ax.plot(xy[m,0]-x0,xy[m,1]-y0,color=CN,lw=2.2,label='LiDAR/NDT section' if k=='A' else None)
    for wp,lab in ((a,'G→N'),(b,'N→G')):
        j=np.argmin(np.abs(ids-wp)); ax.plot(*(xy[j]-[x0,y0]),'o',ms=4,mfc='white',mec='k',mew=0.8)
        ax.annotate(f'{lab} (wp {wp})',xy[j]-[x0,y0],xytext=(6,-3 if lab=='G→N' else 4),textcoords='offset points',fontsize=6.5)
j=0; ax.plot(*(xy[0]-[x0,y0]),'s',ms=4,color='k'); ax.annotate('Start',xy[0]-[x0,y0],xytext=(4,2),textcoords='offset points',fontsize=6.5)
ax.set_aspect('equal'); ax.set_xlabel('East [m]'); ax.set_ylabel('North [m]'); ax.legend(loc='upper right',frameon=False)
fig.savefig(OUT+'course_old.pdf'); plt.close(fig)

# Fig: representative event (#7) full segment
i=7; d=D[i]; ta,tb=switch_times(d)
fig,ax=plt.subplots(3,1,figsize=(3.5,3.6),sharex=True)
ax[0].plot(d.s,100*d.d_gnss,color=CG,label='GNSS'); ax[0].plot(d.s,100*d.d_ndt,color=CN,ls='--',label='LiDAR/NDT')
ax[0].set_ylabel('Lateral dev. [cm]'); ax[0].legend(ncol=2,frameon=False,loc='upper right')
ax[1].plot(d.s,100*d['diff'],color=CK); ax[1].axhline(0,color='k',lw=0.5); ax[1].set_ylabel(r'$\Delta d$ [cm]')
ax[2].plot(d.s,d.steer_act,color=CV); ax[2].set_ylabel('Steering wheel [deg]'); ax[2].set_xlabel('Time [s]')
for a in ax:
    a.axvspan(ta,tb,color=CN,alpha=0.07,lw=0)
    for t in (ta,tb): a.axvline(t,color='k',lw=0.6,ls=':')
ax[0].text(ta+0.2,ax[0].get_ylim()[0]+2,'G→N',fontsize=6.5); ax[0].text(tb-1.9,ax[0].get_ylim()[0]+2,'N→G',fontsize=6.5)
fig.align_ylabels(); fig.savefig(OUT+'event_rep.pdf'); plt.close(fig)

# Fig: all 20 events aligned & normalized discrepancy
fig,ax=plt.subplots(1,2,figsize=(3.5,1.9),sharey=True)
for k,(kind,a) in enumerate((('G->N',ax[0]),('N->G',ax[1]))):
    x=T[T.kind==kind]
    for _,r in x.iterrows():
        d=D[r.seg]; t0=r.t_trig+r.lag; m=(d.s>=t0-0.5)&(d.s<=t0+(2.0 if kind=='G->N' else min(1.0,r.post_window)))
        a.plot(d.s[m]-t0,d['diff'][m]/(r.d_pre_cm/100),color=CK,lw=0.6,alpha=0.7)
    tt=np.linspace(-0.5,2.0,200); med=np.median(np.abs(x.d_pre_cm))/100
    a.plot(tt,np.where(tt<0,1,np.minimum(1,0.1*np.clip(tt,0,None)/med)),color=CS,lw=1.4,ls='--',label='Design (0.1 m/s)')
    a.set_title('GNSS→NDT' if kind=='G->N' else 'NDT→GNSS',fontsize=8); a.set_xlabel('Time from compensation [s]')
    a.set_ylim(-0.6,1.8); a.axhline(0,color='k',lw=0.5)
ax[0].set_ylabel(r'$\Delta d(t)/\Delta d_{\mathrm{pre}}$'); ax[0].legend(frameon=False,loc='upper right')
fig.savefig(OUT+'events_norm.pdf'); plt.close(fig)

# Fig: jump seen by controller, hard vs SM
fig,ax=plt.subplots(figsize=(3.5,1.8))
x=np.arange(len(T)); lab=[f"{r.seg}{'a' if r.kind=='G->N' else 'b'}" for _,r in T.iterrows()]
ax.bar(x-0.2,np.abs(T.jump_hard_cm),0.38,color='#b0afaa',label='Without compensation (=|Δd| at switch)')
ax.bar(x+0.2,np.abs(T.jump_seen_cm),0.38,color=CS,label='Observed with Smooth Move')
ax.set_xticks(x); ax.set_xticklabels(lab,fontsize=6); ax.set_ylabel('Pose step seen by\ncontroller [cm]'); ax.set_xlabel('Transition (a: GNSS→NDT, b: NDT→GNSS; number = run)')
ax.legend(frameon=False,fontsize=6.5,loc='upper right'); ax.set_ylim(0,14)
fig.savefig(OUT+'jump_bars_old.pdf'); plt.close(fig)

# Fig: simulation time response (dd=0.077 and 0.5) hard vs SM
fig,ax=plt.subplots(2,2,figsize=(3.5,2.8),sharex=True)
for c,dd in enumerate((0.077,0.5)):
    for mode,col,ls in (('hard','#b0afaa','-'),('sm',CS,'--')):
        r=simulate(V,*offsets(dd,0,mode),T=12)
        ax[0,c].plot(r['t'],np.degrees(r['cmd'])*GEAR,color=col,ls=ls,label='Hard switch' if mode=='hard' else 'Smooth Move')
        ax[1,c].plot(r['t'],100*r['e'],color=col,ls=ls)
    ax[0,c].set_title(f'$\\Delta d$ = {dd*100:.1f} cm',fontsize=8); ax[1,c].set_xlabel('Time [s]')
ax[0,0].set_ylabel('Steering wheel\ncommand [deg]'); ax[1,0].set_ylabel('Lateral position\nchange [cm]'); ax[0,0].legend(frameon=False,fontsize=6.5)
fig.align_ylabels(); fig.savefig(OUT+'sim_time.pdf'); plt.close(fig)

# Fig: design envelope vs discrepancy
dds=np.linspace(0.0,0.8,17)[1:]; dps=np.linspace(0,3,13)[1:]
H=[metrics(simulate(V,*offsets(v_,0,'hard'),T=30)) for v_ in dds]; S=[metrics(simulate(V,*offsets(v_,0,'sm'),T=30)) for v_ in dds]
Hp=[metrics(simulate(V,*offsets(0,v_,'hard'),T=30)) for v_ in dps]; Sp=[metrics(simulate(V,*offsets(0,v_,'sm'),T=30)) for v_ in dps]
fig,ax=plt.subplots(1,2,figsize=(3.5,1.9),sharey=True)
ax[0].plot(100*dds,[m['wheel_cmd_peak_deg'] for m in H],color='#b0afaa',marker='o',ms=2.5,label='Hard switch')
ax[0].plot(100*dds,[m['wheel_cmd_peak_deg'] for m in S],color=CS,ls='--',marker='s',ms=2.5,label='Smooth Move')
ax[1].plot(dps,[m['wheel_cmd_peak_deg'] for m in Hp],color='#b0afaa',marker='o',ms=2.5)
ax[1].plot(dps,[m['wheel_cmd_peak_deg'] for m in Sp],color=CS,ls='--',marker='s',ms=2.5)
lo,hi=np.abs(T.d_pre_cm).min(),np.abs(T.d_pre_cm).max(); ax[0].axvspan(lo,hi,color=CN,alpha=0.15,lw=0); ax[0].text(hi+2,30,'Tokoname\nrange',fontsize=6,color=CN)
for a in ax: a.axhline(13.0,color=CV,lw=0.7,ls=':')
ax[1].text(1.3,4,'weaving\n(±13°)',fontsize=6,color=CV)
ax[0].set_xlabel(r'$|\Delta d|$ [cm]'); ax[1].set_xlabel(r'$|\Delta\psi|$ [deg]')
ax[0].set_ylabel('Peak steering wheel\ncommand [deg]'); ax[0].legend(frameon=False,fontsize=6.5,loc='upper left')
fig.savefig(OUT+'sim_envelope.pdf'); plt.close(fig)

# Fig: steering around G->N: all 10 events, showing trough precedes switch
fig,ax=plt.subplots(figsize=(3.5,1.8))
for _,r in T[T.kind=='G->N'].iterrows():
    d=D[r.seg]; t0=r.t_trig+r.lag; m=(d.s>=t0-1)&(d.s<=t0+3)
    ax.plot(d.s[m]-t0,d.steer_cmd[m]*GEAR - np.interp(t0,d.s,d.steer_cmd)*GEAR,color=CK,lw=0.6,alpha=0.7)
r=simulate(V,*offsets(-np.median(T[T.kind=='G->N'].d_pre_cm)/100,0,'sm'),T=3)
ax.plot(r['t'],np.degrees(r['cmd'])*GEAR,color=CS,lw=1.5,ls='--',label='Contribution of Smooth Move (model)')
ax.axvline(0,color='k',lw=0.6,ls=':'); ax.set_xlabel('Time from GNSS→NDT compensation [s]'); ax.set_ylabel('Δ steering wheel\ncommand [deg]')
ax.legend(frameon=False,fontsize=6.5,loc='upper left')
fig.savefig(OUT+'steer_gn.pdf'); plt.close(fig)
print('ok')
