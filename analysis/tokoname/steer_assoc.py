"""Association between the increase of the steering command 1.5 s after a GNSS->NDT handover and |Δd_pre| (analysis for an earlier draft of the manuscript; not used in the article). Also shows how the strength of the association changes with the definition."""
from load import *
import pandas as pd
from scipy.stats import spearmanr, pearsonr
from route import arc, SW
from events import switch_times
T=pd.read_csv(os.path.join(HERE,'event_metrics.csv')); GEAR=20
DEFS={'c(tc+1.5)-c(tc) [manuscript]':lambda s,c,tc: np.interp(tc+1.5,s,c)-np.interp(tc,s,c),
      'mean[tc,tc+1.5]-c(tc)':lambda s,c,tc: c[(s>=tc)&(s<=tc+1.5)].mean()-np.interp(tc,s,c),
      'max[tc,tc+1.5]-c(tc)':lambda s,c,tc: c[(s>=tc)&(s<=tc+1.5)].max()-np.interp(tc,s,c)}
if __name__=='__main__':
    for i in range(1,11):
        d=load(i); ta,tb=switch_times(d); a,b=SW['A'] if d.wp.values[0]<2000 else SW['B']
        print(f'#{i} {d.clock.iloc[0]} segment speed {(arc(b)-arc(a))/(tb-ta)*3.6:.1f} km/h')
    for name,f in DEFS.items():
        v=[];dp=[]
        for i in range(1,11):
            d=load(i); r=T[(T.seg==i)&(T.kind=='G->N')].iloc[0]; tc=r.t_trig+r.lag
            v.append(f(d.s.values,d.steer_cmd.values,tc)); dp.append(abs(r.d_pre_cm))
        v=np.array(v); dp=np.array(dp); k=np.arange(10)!=7
        print(f'{name:26s} as steering wheel {v.min()*GEAR:.1f}..{v.max()*GEAR:.1f} deg  rho {spearmanr(dp,v)[0]:+.2f} (p {spearmanr(dp,v)[1]:.3f})'
              f'  without #8 rho {spearmanr(dp[k],v[k])[0]:+.2f} / r {pearsonr(dp[k],v[k])[0]:+.2f}')
    # slope of the steering command in the 1 s before the handover (positive = already increasing)
    n=0
    for i in range(1,11):
        d=load(i); r=T[(T.seg==i)&(T.kind=='G->N')].iloc[0]; tc=r.t_trig+r.lag; s=d.s.values; m=(s>=tc-1)&(s<=tc)
        k=np.polyfit(s[m],d.steer_cmd.values[m]*GEAR,1)[0]; n+=k>0; print(f'#{i} slope in 1 s before handover {k:+.1f} deg/s')
    print('laps already increasing:',n,'/ 10')
