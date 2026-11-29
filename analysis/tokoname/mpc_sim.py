"""Reproduces the mpc_follower settings used at the time (start-up script all_boot, 2022-10-21) as an unconstrained linear MPC and
compares how steering and vehicle respond when a handover of the localization source changes the lateral offset and heading seen by the controller.
Model: kinematic bicycle + first-order steering lag. Straight road (the relevant Tokoname sections change heading by less than 2 deg).
"""
import numpy as np
from scipy.linalg import expm
WB=4.4; TAU=0.6; GEAR=20.0
N=70; DT_MPC=0.1; DT=0.01; LPF_HZ=3.0
def weights(v):
    return dict(q_lat=0.1, q_yaw=0.0+0.3*v*v, r=1.0+0.25*v*v, qt_lat=10.0, qt_yaw=0.1)
def model(v, dt):
    Ac=np.array([[0,v,0],[0,0,v/WB],[0,0,-1/TAU]]); Bc=np.array([[0],[0],[1/TAU]])
    M=expm(np.block([[Ac,Bc],[np.zeros((1,4))]])*dt); return M[:3,:3], M[:3,3:]
def mpc_gain(v):
    A,B=model(v,DT_MPC); w=weights(v); n=3
    Aex=np.zeros((N*n,n)); Bex=np.zeros((N*n,N)); Ak=np.eye(n)
    for k in range(N):
        Ak=A@Ak; Aex[k*n:(k+1)*n]=Ak
        for j in range(k+1): Bex[k*n:(k+1)*n,j:j+1]=np.linalg.matrix_power(A,k-j)@B
    Q=np.diag([w['q_lat'],w['q_yaw'],0]); Qt=np.diag([w['qt_lat'],w['qt_yaw'],0])
    Qex=np.kron(np.eye(N),Q); Qex[-n:,-n:]=Qt
    H=Bex.T@Qex@Bex+w['r']*np.eye(N); K=-np.linalg.solve(H,Bex.T@Qex@Aex)
    return K[0]
def simulate(v, off_e, off_psi, T=12.0, delay=0.0):
    """off_e(t), off_psi(t): lateral and heading offsets seen by the controller (caused by the handover). The goal is to keep the true values at 0."""
    K=mpc_gain(v); A,B=model(v,DT); x=np.zeros(3); u_f=0.0
    a=np.exp(-2*np.pi*LPF_HZ*DT); nd=int(round(delay/DT)); buf=[0.0]*(nd+1)
    out=[]
    for k in range(int(T/DT)):
        t=k*DT; meas=np.array([x[0]+off_e(t), x[1]+off_psi(t), x[2]])
        u=float(K@meas); u_f=a*u_f+(1-a)*u; buf.append(u_f); ua=buf.pop(0)
        out.append((t,x[0],x[1],x[2],u_f)); x=A@x+B[:,0]*ua
    o=np.array(out); t,e,psi,dl,uc=o.T
    ay=v*v*np.tan(dl)/WB
    return dict(t=t,e=e,psi=psi,delta=dl,cmd=uc,ay=ay,jy=np.gradient(ay,DT))
def metrics(r):
    w=np.degrees(r['cmd'])*GEAR
    return dict(wheel_cmd_peak_deg=np.abs(w).max(), wheel_rate_peak_dps=np.abs(np.gradient(w,DT)).max(),
                ay_peak=np.abs(r['ay']).max(), jerk_peak=np.abs(r['jy']).max(), e_final_cm=100*r['e'][-1])
def offsets(dd, dpsi_deg, mode, rate_d=0.1, rate_psi_deg=0.1):
    """dd: lateral difference new source - old source [m]. mode='hard' = step at t=0, 'sm' = Smooth Move (no step, recovered at a fixed rate)."""
    dp=np.radians(dpsi_deg); rp=np.radians(rate_psi_deg)
    if mode=='hard': return (lambda t: dd*(t>=0)), (lambda t: dp*(t>=0))
    return (lambda t: np.sign(dd)*min(abs(dd),rate_d*max(t,0))), (lambda t: np.sign(dp)*min(abs(dp),rp*max(t,0)))
