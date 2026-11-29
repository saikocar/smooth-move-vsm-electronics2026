"""Plots the two handovers of each segment aligned in time (t=0 = passing the handover-trigger waypoint)."""
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from load import *; from route import *
D=load_all()
def switch_times(d):
    wp=d.wp.values; s=d.s.values; a,b=SW['A'] if wp[0]<2000 else SW['B']
    return s[np.argmax(wp>=a)], (s[np.argmax(wp>=b)] if (wp>=b).any() else None)
if __name__=='__main__':
    for which,(pre,post) in [('g2n',(-0.6,4)),('n2g',(-4,1))]:
        fig,ax=plt.subplots(3,10,figsize=(30,8),sharex=True)
        for k,(i,d) in enumerate(D.items()):
            ta,tb=switch_times(d); t=ta if which=='g2n' else tb
            m=(d.s>=t+pre)&(d.s<=t+post); x=d.s[m]-t
            ax[0,k].plot(x,d.d_gnss[m],'#2a78d6',lw=1,label='GNSS'); ax[0,k].plot(x,d.d_ndt[m],'#eb6834',lw=1,label='NDT')
            ax[1,k].plot(x,d['diff'][m],'#52514e',lw=1); ax[1,k].axhline(0,color='k',lw=.5)
            ax[2,k].plot(x,d.steer_cmd[m],'#1baf7a',lw=1)
            ax[0,k].set_title(f'#{i} {which}')
            for a in ax[:,k]: a.axvline(0,color='r',lw=.5); a.grid(alpha=.3)
        ax[0,0].legend(); fig.tight_layout(); fig.savefig(f'../figs/events_{which}.png',dpi=70)
