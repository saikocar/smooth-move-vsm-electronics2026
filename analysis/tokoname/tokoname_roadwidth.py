"""From the ADAS vector map of Tokoname (Chubu Centrair International Airport), measures for each route point in the LiDAR/NDT sections
the lateral distance to the lane lines and road edges on the left and right. Coordinates: map x = point.Ly, y = point.Bx (same as the route csv)."""
import csv, math, os, numpy as np, sys
M=os.environ['TOKONAME_MAP_DIR'].rstrip('/') + '/'  # directory of the vector map of the Tokoname route (not distributed)
P={int(r['PID']):(float(r['Ly']),float(r['Bx'])) for r in csv.DictReader(open(M+'ADASmap/point.csv'))}
L={int(r['LID']):(int(r['BPID']),int(r['FPID'])) for r in csv.DictReader(open(M+'ADASmap/line.csv'))}
def segs(fn):
    out=[]
    for r in csv.DictReader(open(M+'ADASmap/'+fn)):
        b,f=L[int(r['LID'])]; out.append(P[b]+P[f])
    return np.array(out)
RE=segs('roadedge.csv'); WL=segs('whiteline.csv')
W=[r for r in csv.DictReader(open(M+'csv/1_aeon_boatracego/use1.csv'))]
def cross(px,py,nx,ny,S,R=12.0):
    """Signed distance (left +) from the point (px,py) along the normal (nx,ny) to the intersection with the set of line segments S."""
    x1,y1,x2,y2=S.T; dx,dy=x2-x1,y2-y1
    den=nx*dy-ny*dx; ok=np.abs(den)>1e-9
    t=np.where(ok,((x1-px)*dy-(y1-py)*dx)/np.where(ok,den,1),np.nan)   # distance along the normal
    u=np.where(ok,((x1-px)*ny-(y1-py)*nx)/np.where(ok,den,1),np.nan)   # position on the segment 0..1
    t=t[ok&(u>=0)&(u<=1)&(np.abs(t)<R)]
    left=t[t>0].min() if (t>0).any() else np.nan
    right=-t[t<0].max() if (t<0).any() else np.nan
    return left,right
rows=[]
for a,b,name in [(1444,1587,'section 1 (wp1444-1587)'),(2222,2346,'section 2 (wp2222-2346)')]:
    for i in range(a,b+1):
        w=W[i]; x,y=float(w['x']),float(w['y']); i2=min(i+1,len(W)-1)
        hx,hy=float(W[i2]['x'])-x,float(W[i2]['y'])-y; n=math.hypot(hx,hy); hx,hy=hx/n,hy/n
        nx,ny=-hy,hx
        wl,wr=cross(x,y,nx,ny,WL); el,er=cross(x,y,nx,ny,RE)
        rows.append((name,i,wl,wr,el,er))
import collections
g=collections.defaultdict(list)
for r in rows: g[r[0]].append(r)
for k,v in g.items():
    a=np.array([r[2:] for r in v],float)
    print(k, 'n=%d'%len(v))
    for j,lab in enumerate(['whiteline left','whiteline right','roadedge left','roadedge right']):
        c=a[:,j]; c=c[~np.isnan(c)]
        if len(c): print('  %-16s median %.2f m  min %.2f  max %.2f  (found %d)'%(lab,np.median(c),c.min(),c.max(),len(c)))
    lw=a[:,0]+a[:,1]; lw=lw[~np.isnan(lw)]
    if len(lw): print('  lane width (white-white) median %.2f  min %.2f max %.2f'%(np.median(lw),lw.min(),lw.max()))
    for i in [0,len(v)//2,len(v)-1]:
        print('   wp',v[i][1],' WL L/R %.2f/%.2f  RE L/R %.2f/%.2f'%v[i][2:])
