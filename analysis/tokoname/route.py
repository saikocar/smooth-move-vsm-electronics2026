import csv, numpy as np, os
HERE=os.path.dirname(os.path.abspath(__file__))
r=list(csv.DictReader(open(os.path.join(HERE,'../route/use1_aeon_boatracego.csv'))))
ids=np.array([int(x['id']) for x in r]); xy=np.array([[float(x['x']),float(x['y'])] for x in r])
yaw=np.array([float(x['yaw']) for x in r]); vset=np.array([float(x['velocity']) for x in r])
trig=np.array([int(x['localizer_change_trigger']) for x in r])
s_arc=np.r_[0,np.cumsum(np.hypot(*np.diff(xy,axis=0).T))]
def arc(wp): return np.interp(wp, ids, s_arc)
SW={'A':(1444,1587),'B':(2222,2346)}
