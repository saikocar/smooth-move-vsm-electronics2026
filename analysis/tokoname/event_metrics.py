"""Quantifies the 20 handovers.
t_trig: time of passing the handover-trigger waypoint. The application of the correction is detected as a step in diff (= NDT - GNSS, between corrected poses).
e_active: lateral offset seen by the controller (old source before the handover, new source after).
"""
from load import *; from events import switch_times
import pandas as pd
D=load_all(); R=[]
for i,d in D.items():
    s=d.s.values; df=d['diff'].values; g=d.d_gnss.values; n=d.d_ndt.values
    ta,tb=switch_times(d)
    for kind,t in (('G->N',ta),('N->G',tb)):
        if t is None: continue
        w=np.where((s>=t-1.0)&(s<=t+1.0))[0]
        step=np.abs(np.diff(df[w])); j=w[np.argmax(step)]+1     # right after the largest step
        pre=np.where((s>=s[j]-0.35)&(s<s[j]-0.05))[0]
        dpre=np.median(df[pre]); dpost=df[j]
        src_old,src_new=(g,n) if kind=='G->N' else (n,g)
        e_jump=src_new[j]-src_old[j-1]                          # step seen by the controller (with correction)
        # recovery: until diff has returned to 80% of dpre
        after=np.where((s>s[j])&(s<s[j]+4))[0]
        rec=after[np.abs(df[after]-dpost)>=0.8*abs(dpre-dpost)] if len(after) else []
        t_rec=(s[rec[0]]-s[j]) if len(rec) else np.nan
        rate=0.8*abs(dpre-dpost)/t_rec if t_rec==t_rec and t_rec>0 else np.nan
        R.append(dict(seg=i,kind=kind,t_trig=round(t,2),lag=round(s[j]-t,2),d_pre_cm=100*dpre,resid_cm=100*dpost,
                      jump_seen_cm=100*e_jump,jump_hard_cm=100*(-dpre if kind=='G->N' else dpre),t_rec80=t_rec,rate_mps=rate,
                      post_window=s[-1]-s[j]))
T=pd.DataFrame(R)
if __name__=='__main__':
    pd.set_option('display.width',200); print(T.round(3).to_string(index=False))
    T.to_csv('../analysis/event_metrics.csv',index=False)
    for k in ('G->N','N->G'):
        x=T[T.kind==k]; print(k,'|d_pre| median %.1f cm (max %.1f); |resid| median %.1f cm; |jump seen| median %.1f cm; rate median %.3f m/s'%(
            x.d_pre_cm.abs().median(),x.d_pre_cm.abs().max(),x.resid_cm.abs().median(),x.jump_seen_cm.abs().median(),x.rate_mps.median()))
