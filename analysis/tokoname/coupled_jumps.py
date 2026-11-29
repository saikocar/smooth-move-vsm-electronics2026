"""GNSS jumps (>5 cm per sample) while NDT is in use, and simultaneous changes of NDT (analysis for an earlier draft of the manuscript).
Reconstructed on 2026-09-26; the original counting script is not available. The split by direction and the base rate depend on how a "change" of NDT is defined."""
from load import *
import pandas as pd
T=pd.read_csv(os.path.join(HERE,'event_metrics.csv')); rng=np.random.default_rng(0)
def run(mode):
    tot=hit=same=bh=bn=0
    for i in range(1,11):
        d=load(i); s=d.s.values; g=d.d_gnss.values; n=d.d_ndt.values
        ra=T[(T.seg==i)&(T.kind=='G->N')].iloc[0]; rb=T[(T.seg==i)&(T.kind=='N->G')].iloc[0]
        t0=ra.t_trig+ra.lag+1.5; t1=rb.t_trig+rb.lag-0.1        # exclude the correction and recovery intervals
        dg=np.diff(g); dn=np.diff(n); sm=s[1:]; act=(sm>t0)&(sm<t1)
        def ch(j):
            w=np.abs(sm-sm[j])<=0.1
            if mode=='maxabs': return dn[np.where(w)[0][np.argmax(np.abs(dn[w]))]]
            return n[1:][w][-1]-n[:-1][w][0]
        for j in np.where(act&(np.abs(dg)>0.05))[0]:
            c=ch(j); tot+=1
            if abs(c)>0.01: hit+=1; same+=np.sign(c)==np.sign(dg[j])
        for j in rng.choice(np.where(act)[0],300): bn+=1; bh+=abs(ch(j))>0.01
    print(f'{mode:7s} GNSS jumps {tot}  NDT also changed {hit} ({hit/tot:.0%})  same direction {same} / opposite {hit-same}  base rate {bh/bn:.0%}')
if __name__=='__main__':
    run('maxabs'); run('net')
